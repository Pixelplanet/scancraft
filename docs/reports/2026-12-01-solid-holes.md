# Make Solid: bracket screw holes and rim slits (2026-12-01, chain solid-holes)

Branch `agent/j-20261201-143345-8487`, based on `dde481e`.

## What was reported

On the three Revo shell scans (Import, Align All, Make Solid, app defaults):

1. The round screw holes in the mounting brackets (tabs) at the rim are closed in the solid although
   the scans show them open (an earlier build had the bracket hole at 1.44 mm free radius).
2. Thin open slits along the front rim remain: the solid is watertight but has genus 10.

The job was to find out whether the bracket-hole opening regressed and why, to bridge narrow rim
slits without closing real openings, and to keep the synthetic through-holes and vents open.

## Result in one paragraph

**No behaviour change is committed.** The measurements below show that:

* The one bore-shaped opening the filler finds on the part (clear radius 1.2–1.7 mm, raw scans'
  free radius 2.62 mm) is **closed by the Poisson solve**, not by the filler: it stays closed with
  hole filling off, with completion off as well, and at every cell size tried (0.3, 0.4, 0.5 mm).
  Without a bore's wall in the data the solve closes a small clear hole through a thin wall.
* Genus 10 is mostly there without any hole work: 8 handles with `HOLES=0`, 9 with `COMPLETION=0`,
  9 with `BRIDGE=0`. The hole filler adds 2 handles (bridging 1 of them), completion 1. So
  "slit bridging" cannot lower the genus: the handles are made by the solve from the raw data.

What would work is a different mechanism: synthetic points on a kept bore's wall (so the solve has
something to follow), and a solve-side repair for the rim handles. Both are described below with
the evidence. The two bracket holes the user reports were not located independently, so a
filler-side cause for *those* two cannot be ruled out from this data — see "Not verified".

## Measurements

All numbers on the published set `revo-shell-v1` (`tools/testdata/fetch.sh --dest $HOME/testdata`),
the app path (`make_solid_of_the_revo_scans_end_to_end`, app defaults, cell 0.4 mm), and the same
input replayed through `examples/solid_ply.rs` (identical report: 1 311 901 vertices, 2 623 838
triangles, genus 10, so the replay is exact).

| run (commit `dde481e`) | genus | components | holes filled / fill points | notes |
| --- | --- | --- | --- | --- |
| app e2e (baseline) | **10** | 1 | 134 / 8 679 | watertight, wall 3.018 mm, 2 623 838 triangles |
| `HOLES=0` (no hole filling at all) | **8** | 1 | 0 / 0 | bracket-type hole **still closed** |
| `COMPLETION=0` | **9** | 1 | 43 | |
| `BRIDGE=0` (bridging off) | **9** | 1 | 87 | bridging adds one handle |
| `HOLES=0 COMPLETION=0` | 9 | 1 | 0 | bore region still closed (axis crossings −1.54 / −5.04 mm) |
| `CELL=0.3` (finer solve) | **15** | 1 | 133 | 4.70 M triangles; 208 self-intersections → 8 and 208 folds → 3 after repair; bore still closed → a finer solve is *not* the answer |
| `CELL=0.5` | 10 | 1 | – | 1.67 M triangles, 17 self-intersections → 0, 50 folds → 0 |
| rim guard experiment (no completion point within 1.6 mm of a sheet's coverage end) | 10 | 1 | 133 | completion points 48 191 → 46 313; defects fell 53 → 0 self-intersections but **one folded edge left** (baseline 122 → 0): rejected |

Reproduce:

```text
bash tools/testdata/fetch.sh --dest $HOME/testdata
SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt SCANCRAFT_SOLID_OUT=$HOME/eval/e2e \
  cargo test --release -p scancraft make_solid_of_the_revo_scans_end_to_end -- --ignored --nocapture

# one-off: dump the app's exact Make Solid input, then replay in ~70 s without the app
#   (set SCANCRAFT_SOLID_DUMP=$HOME/eval/dump in the environment of the test above)
SCANCRAFT_MESH_MARKERS=$HOME/eval/dump/markers.csv HOLES=0 \
  cargo run --release -p scancraft-mesh --example solid_ply -- $HOME/eval/dump/input.ply $HOME/eval/s
```

`solid_ply` reads `HOLES`, `COMPLETION`, `BRIDGE` from the environment (see its header).

### The bracket hole

The hole filler found exactly **one** bore-shaped region on the whole part, at
(39.5, 29.7, 521.4) (the seed's sheet frame; the region is 31–36 px of 0.5 mm at window 24 mm, clear
radius 1.2–1.7 mm; the raw scans' free radius there is 2.62 mm). Its decision in the current code:

* `both_faces_round` = **false**: within 6 mm of the bore the only points are S2 and S3 on the
  *same* face (mean normals (0.32, 0.48, 0.65) and (0.12, 0.68, 0.29)); the nearest S1 points
  (0.55, −0.25, 0.46) 5–6 mm away are a surface at an angle, not the plate's opposite face.
* `bore_wall_share` = **0.00–0.06**: no measured point in any direction faces the axis at the
  bore's radius, i.e. the drilled wall of the hole was not scanned (the hole is dark).
* `HOLES=0` on this input: the solid is still closed there (axis crossings at −0.94 / −3.53 mm,
  free radius 0.00 mm with `solid_probe`; with completion off as well: −1.54 / −5.04 mm, free radius
  0.00 mm).

So the 2026-11-26 change (`844fc09`, `both_faces_round`) did not *cause* this: the hole region is
filled, but even a kept bore becomes a closed pit because the solve has no bore-wall evidence. The
earlier 1.44 mm free radius (2026-11-26, before `844fc09`) came from the plain `through_bore`
criterion (clear, round axis) *without* synthetic bore-wall data; that criterion is also what kept
data gaps open as tunnels through thin walls, which is why it was made stricter.

### Why genus 10 cannot be lowered from the hole filler

Ablation above: 8 handles survive with no hole filling; the filler's 134 patches add 2 (bridging
adds 1, plain enclosed patches 1), and completion adds 1. The handles come from the banded Poisson
solve (cell 0.4 mm, band 3 mm) closing thin coverage gaps in the rim region and beside the bosses,
where the source is a sparse edge of the inside scans. `min_span`-based bridging only sees gaps
inside one sheet; at a rim the sheet ends, so there is no span to bridge, and a guard that stops
completion at the sheet's coverage end changed nothing (table above).

## What to try next (with the measurements to judge it)

1. **Carry a kept bore through the wall with synthetic wall points.** In `holes_at`, for a kept
   bore, emit points on the bore's cylinder (radius r + 0.3 mm, 0.5 mm apart, normals pointing at
   the axis) from the sheet to `bore_wall_mm` behind it, and let the solve follow them. I tried
   this locally, behind a new `HoleConfig::bore_wall_mm` (0 = off); it is **not committed** in this
   branch. With the *current* acceptance rule nothing changes (the only bore candidate is rejected
   by `both_faces_round`, so the branch never runs); enabling the plain `through_bore` acceptance
   as well is what would need a new guard, because that acceptance is the one that creates tunnels
   from one-sided data gaps.
   A candidate guard: the sheet's own cut face (a tab's edge, `edge_pts` with normals across the
   sheet) within ~1.5 bore diameters of the opening, which the bracket hole has (25 across-facing
   points at 1.2–5.8 mm) and a sticker gap in a wide sheet does not. Test both the synthetic
   one-sided bracket (`bracket_plate`) and `dropout_in_a_thin_one_sided_wall_gives_no_tunnel`.
2. **Decide the fills per *pair* of faces, not per face.** `both_faces_round` asks whether the
   plate's other face is behind the ring; for a bracket tab whose far side was never scanned the
   answer is no, and no local test can tell it from a dropout. Marking the tab from its thin,
   edge-bounded geometry (a strip of sheet whose coverage ends within a few mm on two sides) would.
3. **The genus needs a solve-side fix, not a filler-side one.** Options: a thinner band / finer
   cell at the rim (cost: the solve is already 15 s at 0.4 mm), or a post-extraction repair that
   finds the small handles and closes them (there is no such pass today; `cleanup::repair` only
   relaxes self-intersections and folds).

## Changes in this branch

* `SolidReport` input dump for replay (`SCANCRAFT_SOLID_DUMP`, `solid.rs::dump_solid_input`):
  writes `input.ply` + `markers.csv` in `solid_ply`'s format. Diagnostic only, no behaviour change;
  it turns a 4-minute app run into a 70-second replay of the exact same input. The `input.ply` also
  carries a `scan` uchar property, so every scan id survives the replay (the dump's colour slots
  covered ids 1–4 and the replay's default colour table only 1–3), and a marker with `scan: None`
  is written as an empty `scan` field, which
  `solid_ply` reads back as `None` rather than as scan 0. A dump that cannot be written (bad path,
  full disk) is reported on stderr and does not stop Make Solid.
* `examples/solid_probe.rs`: the free radius of an opening in a solid, through the mesh (the
  repository had no tool for this: see `docs/reports/2026-11-30-fix-solid-tilt-2.md` §2, last
  bullet). On the baseline solid, the bore region above gives crossings at −0.79 and −4.10 mm
  along the axis and a free radius of **0.00 mm**:

  ```text
  cargo run --release -p scancraft-mesh --example solid_probe -- solid.ply "39.5,29.7,521.4,0.32,0.48,0.65"
  ```

  The ±`BLOCK` rule counts any triangle crossing the ray's line within 3 mm of the point, so a
  neighbouring wall or the far face of a thin part can make an open hole read 0.00 mm, and a plate
  thicker than `BLOCK` can read free over its own material (the surface the point sits on is
  excluded). `--selftest` runs the same probe on an in-memory 2 mm washer with a 2 mm through-hole
  and checks the positive and negative controls: the hole reads 1.75 mm free (the 64-gon inradius,
  0.25 mm steps), solid plate reads 0.00 mm.
* This report. No change to hole filling, completion or the solve: the measurements above say any
  of them would be a guess, and the brief asks for a change only if it is clearly better on the
  real scans.

## Not verified

* The bracket holes' identity: the filler's only bore-shaped region is at (39.5, 29.7, 521.4); I
  found no second such region and no other closed round hole in the solid, but the user's "two
  brackets" were not located independently. Revo's small-radius entries (the ones on bracket edges
  and bosses) in the placed frame are: S1 r 1.5 at (104.4, −43.8, 395.3) (in empty space in the raw
  S1 preview, 63 mm from its nearest point — a marker on a block Revo cropped), S2 r 1.09 at
  (85.9, 81.1, 420.3) and S3 r 1.06 / 1.13 at (59.7, 60.0, 465.6) and (145.9, 132.1, 470.7). The
  solid is closed at all of them (free radius 0.00 mm, `solid_probe`), but none of them sits on an
  obvious tab and none shows a bore-shaped region in the filler's own log. If the user's holes are
  elsewhere, the cause could be a filler patch instead; the tooling added here (input dump +
  `solid_probe`) makes locating them a matter of one free-radius probe per candidate.
* No window was opened (no display in the sandbox).

## Review fixes (run 2)

A code review of this branch found no high-severity problems and five low ones. All five were
checked against the code; all held and are fixed. Nothing here changes the mesher.

1. **`dump_solid_input` unwrapped I/O errors** (`solid.rs`). With `SCANCRAFT_SOLID_DUMP` set to an
   unwritable path or on a full disk, Make Solid panicked and the user lost the result for a
   diagnostic. It now returns `io::Result<()>` (including an explicit `flush()`), and `build_solid`
   prints the error to stderr and carries on.
2. **A scanless marker replayed as scan 0** (`markers.csv`). `k.scan.map_or(0, ..)` wrote `S0` for
   `scan: None`, which `solid_ply::read_markers` reads back as `Some(0)`. The dump now writes an
   empty field for `None` (the reader already maps empty to `None`).
3. **Scan ids beyond the colour table were lost** (`col` wrote black for ids outside 1–4, which
   `solid_ply` reads as scan 0). `input.ply` now carries an extra `property uchar scan`, and
   `solid_ply::read_ply` uses it when present, so every `u8` id round-trips. The colour table is
   only a fallback for hand-made PLYs; its 1–3 limit is documented. `solid_ply` prints the count of
   each scan id present, not just the first four.
4. **The report described uncommitted code** ("implemented this behind a new
   `HoleConfig::bore_wall_mm`"). That experiment was tried locally and is not in the branch; the
   text now says so. The `§128` reference was a line number; it is now `§2, last bullet` of the
   2026-11-30 report.
5. **`solid_probe` had no positive control.** The ±`BLOCK` rule can block an open hole next to
   geometry, so its 0.00 mm figures needed a known-open case. `--selftest` now builds a 2 mm-thick
   washer with a 2 mm through-hole in memory and checks the hole reads 1.75 mm free (the 64-gon
   inradius at 0.25 mm steps) while solid plate reads 0.00 mm. The module comment and "Changes in
   this branch" above now spell out the ±`BLOCK` caveat.

New test: `solid::tests::solid_input_dump_keeps_scan_ids_and_scanless_markers` (findings 2 and 3;
it asserts the empty scan field, the `scan` property, the byte values in `input.ply`, and that an
unwritable target is an `Err`, not a panic).

Re-verified on the real scans after the fixes: the e2e writes the dump, and replaying it gives
`per scan {1: 292742, 2: 184632, 3: 335321}`, 1 311 901 vertices, 2 623 838 triangles, genus 10,
watertight — identical to the app's own run (`solid_report.json`: genus 10, 1 component, wall
3.018 mm). `cargo test --release -p scancraft-mesh --lib`: 144 passed, 0 failed, 3 ignored.

Self-check output (`cargo run --release -p scancraft-mesh --example solid_probe -- --selftest`):

```text
selftest: 2.00 mm thick washer with a 2.00 mm through-hole, 512 triangles
  axis crossings: []
  free radius through the hole: 1.75 mm
  free radius over solid plate: 0.00 mm
  PASS
```
