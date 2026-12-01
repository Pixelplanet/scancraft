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

**No behaviour change is committed.** The measurements below show that neither symptom is the hole
filler's doing, and that no change inside `solid/holes.rs` can fix them:

* With hole filling switched off (`HOLES=0`) the bracket-type hole is **still closed**: the Poisson
  solve closes a small clear hole through a thin wall when the bore's wall is not in the data.
* Genus 10 is mostly there without any hole work: 8 handles with `HOLES=0`, 9 with `COMPLETION=0`,
  9 with `BRIDGE=0`. The hole filler adds 2 handles (bridging 1 of them), completion 1. So
  "slit bridging" cannot lower the genus: the handles are made by the solve from the raw data.

What would work is a different mechanism (synthetic points on the bore's wall, or a finer solve);
both are described below with the evidence, so the next step can implement one with a target.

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
* `HOLES=0` on this input: the solid is still closed there (ray probe along the axis: crossings at
  0.56 and 3.55 mm, free radius 0.00 mm).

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
   the axis) from the sheet to `bore_wall_mm` behind it, and let the solve follow them. I implemented
   this behind a new `HoleConfig::bore_wall_mm` (0 = off) and measured that with the *current*
   acceptance rule nothing changes (the only bore candidate is rejected by `both_faces_round`, so
   the branch never runs); enabling the plain `through_bore` acceptance as well is what would need
   a new guard, because that acceptance is the one that creates tunnels from one-sided data gaps.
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
  it turns a 4-minute app run into a 70-second replay of the exact same input.
* `examples/solid_probe.rs`: the free radius of an opening in a solid, through the mesh (the
  repository had no tool for this: see `docs/reports/2026-11-30-fix-solid-tilt-2.md` §128). On the
  baseline solid, the bore region above gives crossings at −0.79 and −4.10 mm along the axis and a
  free radius of **0.00 mm**:

  ```text
  cargo run --release -p scancraft-mesh --example solid_probe -- solid.ply "39.5,29.7,521.4,0.32,0.48,0.65"
  ```
* This report. No change to hole filling, completion or the solve: the measurements above say any
  of them would be a guess, and the brief asks for a change only if it is clearly better on the
  real scans.

## Not verified

* The bracket hole's identity: the filler's only bore-shaped region is at (39.5, 29.7, 521.4); I
  found no second such region and no other closed round hole in the solid, but the user's "two
  brackets" were not located independently (Revo's `r = 1.5 mm` marker entry at
  (104.4, −43.8, 395.3) sits in empty space in the raw S1 preview, 63 mm from its nearest point, so
  it is a marker on a block Revo cropped, not a bracket reference).
* No window was opened (no display in the sandbox).
