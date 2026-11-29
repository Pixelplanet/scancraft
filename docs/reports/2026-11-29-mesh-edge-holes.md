# Reconstruct: no new pinholes along convex edges and rims (2026-11-29)

Branch `agent/j-20261129-092926-2df5`, based on `main` (`cd81b86`). Task: `docs/open-issues.md` §2.7
item 1 (finding R2 of `2026-11-29-mesh-holes.md`): since the holes/slots change, Reconstruct leaves
many tiny holes along convex edges, plate rims and relief edges.

All numbers: the 30 synthetic scenes (`synth_scenes`), `synth_eval --truth-isolation --no-align`,
app defaults otherwise. "cbdf027" = before the holes change, "main" = `cd81b86`, "final" = this
branch. Every run on the same scene data. Run on a 4-core Linux worker.

## 1. Cause

New tooling first (§2): `synth_loops` sorts every boundary loop of a mesh against the truth into
**edge** / **face** pinholes (the true surface crosses the loop's middle and was measured there;
edge = true normals within 1 mm differ by > 25°), **openings** (no true surface across: a real hole,
an open rim) and **unmeasured** (true surface across but no merged points there). The ignored
diagnostic `boundary_cells_diagnostic` (`implicit_tests.rs`) lists every marching-cubes cell with a
sign change among its known corners and an unknown corner (the cells the mesh boundary runs
through) and why each unknown corner is unknown.

On main, 79 of the 85 pinhole loops of `box_edges`, `cup_rim_partial`, `flat_markers` and
`relief_fine` are on edges. Two mechanisms:

**A. Plate rims, box edges, relief flanks: a lip of the denser face.** `flat_markers`, plate rim at
x = -50 (top face z = 0 dense, side face scanned at ~2 points/mm², bottom unseen). All 30 boundary
cells at the rim's pinholes have their unknown corners unknown by the *tangential* test. The
corners 0.4 mm outside the side face at the top face's level have values -0.03 … +0.007 instead
of +0.4: with the sharp 60° field normals the side vote and the robust normal weights leave the
field to the top face (the side points' normals are 90° off the gradient: weight e^-3), so the
top face's plane is continued past the edge. The corners one cell further out are unknown, so the
continued top face ends there with an open end: a lip whose end is a pinhole (and, with the grid
plane on the face, sign noise along it). The free-space test does not catch these corners: within
its reach there are 0-1 cross-facing points (the side face is sparse right below the edge, and the
one point at the edge is not "behind the sheet" by its margin). Before the sharp refit the blended
normals turned towards the side face within the refit radius and the field there was positive.

**B. The cup's rim: a sparsely scanned narrow face.** `cup_rim_partial`: 2.5 mm wall, flat rim
seen at a grazing angle. Corners 0.1 mm above the rim come out inside (the outer wall's surface
continued upwards, -0.34 mm; the side vote shuts the rim's points out) and the corners 0.8 mm
above the rim are unknown, because the rim's points are 1.2-1.5 mm apart: further from the corner
along their tangent plane than the tangential limit (1.5 spacings = 1.1 mm). The blended field
alone (cbdf027) is not right there either (370 corners above the rim inside against 142 with the
sharp field; signs checked against the exact cup); it gave 5 long open stretches of the rim
(40-69 mm loops, 590 mm of pinhole perimeter) instead of many small holes (main: 374 mm).

## 2. What changed

| Commit | Change |
| --- | --- |
| `c69e63f` | `synth_eval` writes `prepared.ply` (Reconstruct's input after its prepare step). `synth_loops` (example): loops by kind and the pinholes' summed perimeter per scene; `--remesh` meshes `prepared.ply` again with the current mesher in about a second per scene. `app_pipeline::mesh_prepared`. |
| `ca0eb3e` | `implicit.rs`: **`SurfaceConfig::round_convex_edges`** (on): a grid corner takes the larger of the field over the sharp normals and the field over the blended normals (`PointGrid::nt`, now smoothed like the field normals; `Field::rounded`). Past a convex edge the blended field is positive and closes the lip; at a bore or slot wall it is the smaller one (the wall in the opening), so the sharp wall stays; at a concave edge too. Vertices are still projected onto the sharp field. **`SurfaceConfig::sparse_faces`** (on): a corner beyond the common tangential limit is known where it is within 1.5 local pitches (`local_tangential`, at most 2 × the common limit) of points that lie on opposite sides of it along the surface; past a scan border all points lie on one side and the common limit stands. `reconstruct` split into `field_points` / `corner_values` / `band_corners` (no change on its own). Ignored diagnostics in `implicit_tests.rs`. Tests (below). With both settings off the code is main's. |
| `5872064` | `scancraft_synth::loops` (the classifier as a library module) and the test `reconstruct_leaves_no_pinholes_along_convex_edges`. |
| `c98128a` | Dropped a third part, `Field::past_convex_edge` (a softer free-space check: flip a corner right past an edge when the face beyond sees it in front): it closed some more rim holes (cup 48 → 42, two-pass shell 106 → 99 loops, +2 probes) but flipped corners inside the material beside curved bores: shell screw holes 3.29 → 3.45 and 3.04 → 3.56 mm (true 3.2). |

Side effect: with `round_convex_edges` on, the blended normals are smoothed like the field normals,
and the tangential test (which uses them) sees smoothed normals again, as in cbdf027 (main used the
unsmoothed ones).

Make Solid's `DataSurface` (projection onto the data) uses neither setting: Make Solid is
unchanged (identical probes, rms, genus and watertightness on all 30 scenes).

Tried and not kept (numbers on the same scenes):
- *Outward fill* (unknown corner one cell outside a known one along its gradient gets the
  first-order value): fewer loops, but caps lips past real scan borders: ball_r15 rms 0.050 → 0.063,
  domes +0.004; with the evidence restricted it did nothing once `sparse_faces` was on (250 vs 253
  loops).
- *Local tangential limit everywhere* (no "opposite sides" rule): cup 23 / shell 65 loops, but
  extrapolated open borders: dome_density_steps rms 0.012 → 0.023, ball 0.050 → 0.066.
- *Blended field only where it flips the sign*, projection on the sharp field: relief pit after
  smoothing 0.40 mm (unit test limit 0.2), probes 922.
- *Vertex projection onto the rounded field*: convex edges rounded (relief pit 0.27, unit test
  fails; box_edges probes 11 → 9).

## 3. Results

### 3.1 Reconstruct per scene

Cell: probes passed / probes, rms (mm, output to truth), boundary loops (edge / face pinholes),
Reconstruct seconds (cbdf027 and main runs overlapped with builds: their seconds are not
comparable; see 3.4).

| scene | cbdf027 | main | final |
|---|---|---|---|
| box_edges | 10/33 0.033 18 (e11 f0) | 11/33 0.031 8 (e6 f0) | 10/33 0.030 **0** (e0 f0) |
| cylinder_r15_markers | 59/61 0.025 14 (e10 f0) | 58/61 0.022 12 (e10 f0) | 57/61 0.022 9 (e6 f0) |
| dome_r60_markers | 81/93 0.015 5 (e0 f1) | 90/93 0.010 1 (e0 f0) | 92/93 0.011 1 (e0 f0) |
| dome_r60_noise_005 | 83/93 0.030 5 (e0 f0) | 93/93 0.021 1 (e0 f0) | 92/93 0.022 1 (e0 f0) |
| flat_markers | 81/85 0.037 9 (e4 f0) | 80/85 0.039 15 (e12 f0) | 80/85 0.035 **5** (e2 f0) |
| flat_vents | 78/122 0.093 102 (e27 f32) | 97/122 0.075 56 (e42 f5) | 99/122 0.073 7 (e2 f1) |
| perforated_grille | 142/283 0.110 221 (e131 f4) | 217/283 0.111 59 (e44 f0) | 223/283 0.113 46 (e36 f0) |
| plate_screws_bosses_ribs | 63/75 0.080 162 (e117 f8) | 67/75 0.076 121 (e94 f7) | 67/75 0.080 81 (e52 f7) |
| relief_fine | 35/53 0.044 9 (e5 f1) | 35/53 0.046 15 (e10 f0) | 35/53 0.045 **4** (e1 f0) |
| shell_on_rim | 69/81 0.028 3 (e0 f0) | 74/81 0.028 3 (e0 f0) | 74/81 0.028 3 (e0 f0) |
| shell_two_pass | 74/135 0.128 110 (e38 f28) | 72/135 0.131 120 (e62 f15) | 73/135 0.131 **106** (e53 f18) |
| thin_fins | 14/20 0.104 59 (e27 f3) | 14/20 0.086 56 (e29 f6) | 12/20 0.089 41 (e21 f4) |
| **12 brief scenes** | **789/1134**, loops 717 (pinholes 447) | **908/1134**, loops 467 (342) | **914/1134**, loops 304 (203) |
| ball_r15_marker_holes | 3/72 0.061 9 (e4 f0) | 54/72 0.061 7 (e3 f0) | 57/72 0.063 4 (e0 f0) |
| ball_r15_markers | 46/72 0.056 13 (e3 f0) | 67/72 0.056 10 (e8 f0) | 66/72 0.054 2 (e0 f0) |
| cup_rim_partial | 62/70 0.052 34 (e17 f7) | 63/70 0.045 82 (e56 f8) | 62/70 0.046 **48** (e27 f6) |
| cylinder_r15_marker_holes | 6/61 0.021 12 (e6 f0) | 59/61 0.019 11 (e9 f0) | 58/61 0.020 7 (e4 f0) |
| cylinder_r65_marker_holes | 5/70 0.021 10 (e2 f0) | 68/70 0.017 4 (e3 f0) | 69/70 0.017 1 (e0 f0) |
| cylinder_r65_markers | 69/70 0.027 12 (e9 f0) | 69/70 0.025 12 (e9 f0) | 69/70 0.025 5 (e4 f0) |
| dome_density_steps | 93/99 0.013 10 (e0 f4) | 95/99 0.012 17 (e0 f0) | 96/99 0.012 1 (e0 f0) |
| dome_r60_marker_holes | 9/93 0.009 8 (e0 f0) | 84/93 0.009 2 (e0 f0) | 84/93 0.009 2 (e0 f0) |
| dome_r60_noise_002 | 93/93 0.013 5 (e0 f0) | 92/93 0.010 1 (e0 f0) | 93/93 0.010 1 (e0 f0) |
| dome_r60_noise_010 | 82/93 0.035 5 (e0 f0) | 93/93 0.032 1 (e0 f0) | 92/93 0.032 1 (e0 f0) |
| flat_laser_strays | 84/86 0.049 18 (e8 f6) | 82/86 0.051 21 (e12 f6) | 83/86 0.049 10 (e1 f6) |
| flat_marker_holes | 8/85 0.026 12 (e3 f0) | 79/85 0.033 6 (e4 f0) | 80/85 0.024 2 (e0 f0) |
| flat_plain | 9/13 0.030 14 (e6 f1) | 9/13 0.031 14 (e10 f0) | 10/13 0.027 2 (e1 f0) |
| flat_two_pass_offset | 22/90 0.083 13 (e10 f0) | 21/90 0.086 13 (e9 f0) | 21/90 0.086 4 (e2 f0) |
| flat_two_pass_tilt | 41/90 0.129 12 (e9 f0) | 41/90 0.128 13 (e9 f0) | 40/90 0.127 6 (e4 f0) |
| grazing_cylinder_r30 | 42/50 0.037 2 (e0 f1) | 42/50 0.037 1 (e0 f1) | 42/50 0.038 2 (e0 f1) |
| saddle_marker_holes | 5/77 0.027 44 (e32 f0) | 62/77 0.027 34 (e30 f0) | 62/77 0.027 32 (e29 f0) |
| saddle_markers | 53/77 0.048 32 (e19 f0) | 52/77 0.046 31 (e24 f0) | 52/77 0.046 29 (e17 f0) |
| **18 other scenes** | **732/1361**, loops 265 (pinholes 147) | **1132/1361**, loops 280 (201) | **1136/1361**, loops 159 (102) |

Summed pinhole perimeter (all 30 scenes): cbdf027 6 234 mm, main 3 665 mm, final 2 464 mm;
cup_rim_partial 590 / 374 / 256 mm, shell_two_pass 1 052 / 698 / 509 mm.

Targets: `flat_markers` 5 (≤ 9), `relief_fine` 4 (≤ 9), `shell_two_pass` 106 (≤ 110), `box_edges`
0 (≤ 18) are met; **`cup_rim_partial` 48 is not** (≤ 34; main 82): see 4. Only scene with more loops
than main: `grazing_cylinder_r30` 1 → 2, a 3 mm "unmeasured" loop at the ragged scan border of the
grazing flank (no pinhole in measured surface). Probes: 914 ≥ 908 and 1136 ≥ 1132.

### 3.2 Openings (median width at mid-thickness, mm; probes in brackets; `open a/b` only when not all)

| feature | true | cbdf027 | main | final |
|---|---|---|---|---|
| perforated_grille holes-1.5 | 1.5 | 0.52 open 6/99 (103/198) | 1.397 open 95/99 (137/198) | 1.420 open 96/99 (142/198) |
| perforated_grille holes-3 | 3.0 | 2.797 open 30/36 (32/73) | 3.099 (73/73) | 3.107 (73/73) |
| perforated_grille louvres | 2.0 | 1.76 open 13/18 (7/12) | 2.093 open 17/18 (7/12) | 2.144 (8/12) |
| flat_vents slot-1.5 | 1.5 | 1.099 open 2/5 (8/14) | 1.517 (12/14) | 1.535 (10/14) |
| flat_vents slot-2 | 2.0 | 1.864 open 4/5 (7/14) | 2.040 (10/14) | 2.024 (11/14) |
| flat_vents slot-3 | 3.0 | 2.789 (7/14) | 3.036 (11/14) | 3.040 (12/14) |
| flat_vents slot-4 | 4.0 | 3.772 (10/14) | 4.003 (11/14) | 4.047 (12/14) |
| flat_vents slot-6 | 6.0 | no walls (7/14) | 5.989 (10/14) | 5.978 (11/14) |
| plate screw_hole-1 | 3.2 | no walls (2/3) | 3.330 (2/3) | 3.357 (2/3) |
| plate screw_hole-2 | 3.2 | no walls (1/3) | 3.292 (2/3) | 3.309 (2/3) |
| plate screw_hole-3 | 4.5 | no walls (1/3) | 4.627 (2/3) | 4.608 (2/3) |
| plate screw_hole-4 | 4.5 | 4.58 (1/3) | 4.626 (2/3) | **4.726** (2/3) |
| plate boss-1 (pilot) | 2.5 | 3.004 (4/4) | 2.959 (4/4) | 2.900 (4/4) |
| plate boss-2 (pilot) | 2.5 | 2.164, 2 caps (2/5) | 2.585 (5/5) | 2.625 (5/5) |
| plate boss-3 (pilot) | 2.5 | 2.734 (3/4) | 2.813 (2/4) | 2.876 (2/4) |
| shell_two_pass screw_hole-1 | 3.2 | 2.877 (1/3) | no walls (3/3) | no walls (3/3) |
| shell_two_pass screw_hole-2 | 3.2 | 2.963 (3/3) | 3.292 (3/3) | 3.317 (3/3) |
| shell_two_pass boss-2 (pilot) | 2.5 | none, 1 cap (1/4) | 2.531, 1 cap (0/4) | 2.451, 1 cap (0/4) |
| shell_on_rim screw_hole-1 | 3.2 | 2.243 (1/3) | 3.223 (3/3) | 3.231 (3/3) |
| shell_on_rim screw_hole-2 | 3.2 | 1.578 open 0/1 (0/3) | 3.037 (3/3) | 3.040 (3/3) |

Within 0.05 mm of main with the same or more open stations, except: plate screw_hole-4 +0.10 mm
(one station, wider than true), boss-3 pilot +0.06, louvres +0.051 (all 18 stations open now
against 17). Cause not isolated beyond "the blended field" (with `round_convex_edges` off they are
main's numbers).

### 3.3 Make Solid

Unchanged: probes, rms, genus and watertightness identical to main on all 30 scenes (933/1134 and
1218/1361 probes).

### 3.4 Run time

Reconstruct only, all 30 scenes, one after the other on a quiet machine: cbdf027 16.4 s, main
20.3 s, final 22.2 s (+9 % over main: the blended field is evaluated at every corner).

### 3.5 Unit tests

- `scancraft-mesh` `implicit_tests::corners_just_past_a_convex_edge_are_outside`: a plate with a
  dense top and sparse side faces (normals some degrees off), 320 corners 0.4 mm outside the rim at
  four samplings. Inside (wrong): 133 / 208 / 82 / 162 with both settings off (main's code path),
  76 / 132 / 50 / 90 now; asserts at most 2/3 of the old count.
- `implicit_tests::sparse_faces_are_meshed_between_their_points_but_not_past_their_border`: corners
  above a strip sampled at 1.4 mm pitch: 84 of 85 known (14 without `sparse_faces`); corners 1.2 mm
  past the strip's border: 0 of 17 known either way.
- `scancraft-synth` `loops::tests::reconstruct_leaves_no_pinholes_along_convex_edges` (catalogue
  scenes, label isolation): edge + face pinholes box_edges 0 (≤ 1), flat_markers 2 (≤ 3),
  relief_fine 1 (≤ 3), cup_rim_partial 33 (≤ 35). **Fails on main's `implicit.rs`** (checked:
  box_edges 6 edge pinholes).
- The existing `reconstruct_keeps_holes_with_scanned_bores_open`, `reconstruct_keeps_slots_open_at_their_width`,
  `reconstruct_free_space_*` and `implicit_surface_keeps_small_relief_without_pits` pass (the
  relief test is close: pit after smoothing 0.197 mm, limit 0.2; main 0.190).

A hand-made plate-with-sparse-sides mesh test was tried and not kept: there the loop count swings
from 5 to 25 with the grid offset in both versions (147 loops over 12 samplings now against 203),
too noisy for a crisp assertion; the field-level test above checks the mechanism instead.

## 4. Open problems

- **Cup rim: 48 loops** (target 34; main 82; cbdf027 34 loops but 590 mm of open rim in five long
  stretches, final 256 mm). The rest: corners 0.1 mm above the sparsely scanned rim are inside by
  noise (a rim point's normal tilted by 5° is enough) while the corner above is still unknown where
  the rim's points do not surround it. Tried: an outward fill along the gradient (gradient there is
  the wall's, radial), a fill from the rim's own points (worse: 74), the softer convex check
  (42 loops, but screw holes 0.15-0.53 mm too wide, see §2).
- **Edges a little rounder** where the blended field is the larger one: thin_fins probes 14 → 12
  (1 mm fin's top edge 0.26 → 0.40 mm off, fin tops 0.14-0.18 mm off), box_edges 11 → 10,
  cylinder_r15 / flat_two_pass_tilt / ball / domes -1 each; totals still up by 6 and 4.
- plate screw_hole-4 +0.10 mm, boss-3 pilot +0.06 mm, louvres +0.05 mm (§3.2).
- The blended refit takes neighbours with n·n₀ > 0 only: exactly perpendicular normals (synthetic
  data without normal noise) never enter it, and then the blended field equals the sharp one (no
  effect). Real scans have noisy normals; not a problem seen in the synthetic scenes.
- Thresholds (1.5 local pitches, at most 2 × the common limit, the opposite-sides rule) were chosen
  on the synthetic scenes only; no real-scan check (the real-data tests need local data).
- Not verified: the app GUI (Reconstruct in the app uses `SurfaceConfig { .., ..Default::default() }`
  and gets both settings on), memory on large clouds (one more normal array and a per-point limit).

## 5. How to rerun

```bash
export CARGO_TARGET_DIR=$HOME/target
cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth
cargo run --release -p scancraft-synth --example synth_eval -- $HOME/synth $HOME/eval/final --truth-isolation --no-align
cargo run --release -p scancraft-synth --example synth_loops -- $HOME/synth $HOME/eval/final --csv   # loops by kind
# after changing implicit.rs: re-mesh the saved prepared clouds only (about 1 s per scene)
cargo run --release -p scancraft-synth --example synth_loops -- $HOME/synth $HOME/eval/final cup,shell --remesh
# where a mesh's boundary comes from (cells with an unknown corner, and why)
SCANCRAFT_PREPARED=$HOME/eval/final/flat_markers/prepared.ply SCANCRAFT_DIAG_OUT=cells.csv \
  cargo test --release -p scancraft-mesh --lib boundary_cells_diagnostic -- --ignored --nocapture
cargo test --release -p scancraft-mesh -p scancraft-synth   # mesh 111 passed / 3 ignored
cargo test --release --workspace                            # 649 passed, 0 failed, 21 ignored
```

## Review (second run, 2026-11-29)

A fresh reviewer read the diff and raised six findings. Each was tested before it was changed.
"prev" = the state of §3 above (`bcf4f29`), "now" = this run (`aca1bcc` and the tests/report
after it). Same 30 scenes, `synth_eval --truth-isolation --no-align`, Reconstruct and Make Solid;
the design experiments below re-meshed the saved `prepared.ply` clouds (`synth_loops --remesh`,
total boundary loops of the 30 scenes) or ran `synth_eval --no-solid`, with temporary switches that
are not in the code.

### Summary of the outcome

| | cbdf027 | main | prev (§3) | **now** |
| --- | --- | --- | --- | --- |
| Reconstruct probes, 12 brief scenes | 789 | 908 | 914 | **914** / 1134 |
| Reconstruct probes, other 18 scenes | 732 | 1132 | 1136 | **1136** / 1361 |
| boundary loops, all 30 scenes | 982 | 747 | 463 | **546** |
| pinhole loops (edge + face) | 594 | 543 | 305 | **376** |
| summed pinhole perimeter, mm | 6 234 | 3 665 | 2 464 | **2 778** |
| mesh made up where nothing was measured ("unseen"), mm² | 6 529 | 11 362 | 11 414 | **11 447** |
| mean edge distance over the 41 edge features, mm | | 0.277 | 0.271 | **0.268** |
| Reconstruct seconds, 30 scenes | 16.4 | 20.3 | 22.2 | **21.5** |
| Make Solid | | | identical to main | **identical to main** (2151 probes, genus, watertight, rms on all 30) |

Per scene (loops, main → prev → now): box_edges 8 → 0 → 6, flat_markers 15 → 5 → 4, relief_fine
15 → 4 → 5, shell_two_pass 120 → 106 → 113, cup_rim_partial 82 → 48 → 68, flat_vents 56 → 7 → 22,
thin_fins 56 → 41 → 37. No scene has more loops than main. **The review's fixes cost about 80 of
the 284 loops the first version had gained** (cup 48 → 68, shell 106 → 113, box 0 → 6): the
targets `flat_markers`, `relief_fine`, `box_edges` still hold (4, 5, 6 against 9, 9, 18);
`shell_two_pass` is 113 against a target of 110 (main 120), `cup_rim_partial` 68 against 34
(main 82). The extra loops are where the first version's looser rules invented sheet at borders
and edges (finding 2, 3); the unseen area measured above grew by only 85 mm² (0.7 %) with the
looser rules, so the invented sheet was small, but it was real and cannot be defended in a
module that promises "no invented sheets".

### 1. Edge unit test is loose: confirmed

`3 * wrong <= 2 * wrong_off` let a regression from 40 % to 65 % wrong pass. Measured ratios
(corners wrong with the settings on / with the sharp field alone, 4 samplings): 81/133, 133/208,
50/82, 101/162 (0.56-0.63). Now: absolute bounds 90 / 147 / 56 / 111 (about 10 % above) and
`10 * wrong <= 7 * wrong_off`. Both fail for main's code path (both settings off: wrong == wrong_off,
checked by flipping the defaults).

### 2. `sparse_faces` can bridge real gaps: confirmed (small), fixed

New test `sparse_faces_do_not_bridge_gaps_in_a_dense_sheet`: a flat sheet (pitch 0.5, no wall)
with two fragments 1.2 / 1.6 / 2.0 / 2.6 / 3.4 mm apart, round holes of 1.5 / 2 / 3 mm and slots of
1.5 / 2.5 mm; corners probed over the gap at z = 0, ±0.5; known corners with the setting on must not
exceed the number with it off. The previous code failed it for the three narrowest strips: 873 vs
865 of 915, 1191 vs 1167 of 1281, 1093 vs 1081 of 1647 (+0.9 %, +1.9 %, +0.7 %); holes and slots
were already identical to main (the common limit bridges up to about 2 mm anyway; the free-space
test only sees scanned walls). Two causes, both from the local limit: (a) the pitch came from the
neighbour count in a disc, so every border point (half the neighbours) looked twice as sparse;
(b) the jitter of a dense grid alone puts some points above the common limit (1.5 × the
spacing × 1.2 > 1.3 cells). Fix: the pitch is the distance to the third same-facing neighbour
relative to the middle fifth of that figure over the cloud (on a straight border it is still the
pitch), and only points 1.6 times coarser than typical are sparse (`SPARSE_RATIO`; 1.4 still let
the 2 mm strip pass +12). The test passes (all gaps equal to main). It fails on `bcf4f29`.
The border test now states the actual rule: a sparse sheet is continued 1.5 of its pitches past its
border points (1.2 mm past a 1.4 mm-pitch strip: 10 of 17 corners known; 2.8 mm past it: none).

### 3. Opposite-sides test across tangent planes: confirmed, replaced

Two points either side of an edge (or on opposite faces of a curved surface) give
`a·b < 0` for corners that are not between them, and `between` was cut at the first 64 points in
grid order. Now the points must belong to one sheet (blended normals within `SAME_SHEET` = cos 0.8,
37°) and **two of them suffice**: the opposite-sides requirement is gone, so no common-plane
projection is needed, and the list stops growing as soon as a pair is found (the 64 cap can only
bite when 64 candidates all differ in orientation). New test
`two_sparse_points_make_a_corner_known_only_on_one_sheet` (two points 1.8 mm away, limits 2.0 mm,
common 1.0 mm: normals 0° and 17° apart known; 45° and 90° apart not; fails with `SAME_SHEET` off).
What it costs and why this rule (total loops of the 30 scenes, blended normals unsmoothed, one
setting changed at a time):

| pitch / pairs | loops | cup | shell_two_pass | box_edges | flat_vents |
| --- | --- | --- | --- | --- | --- |
| no `sparse_faces` | 640 | 79 | 128 | 7 | 39 |
| prev: disc-count pitch, any pair with a·b < 0 | 450 | 44 | 99 | 0 | 14 |
| third-neighbour pitch (all points), a·b < 0 | 504 | 57 | 111 | 2 | 22 |
| + sparse only at ratio 1.6 | 557 | 63 | 113 | 7 | 27 |
| + same sheet, offsets in the common plane, > 120° apart | 604 | 78 | 121 | 7 | 33 |
| + same sheet, offsets in the common plane, > 90° apart | 586 | 73 | 115 | 7 | 31 |
| **same sheet, any two (now)** | 541 | 64 | 111 | 7 | 22 |
| any pair, no normals test, any angle (not usable: bridges across edges) | 477 | 45 | 99 | 6 | 18 |

The opposite-sides requirement alone cost 45-65 loops (a corner a pitch past the border of a
sparse rim has points on one side only), so the pair rule is "two points of one sheet" and the extension
past a border is documented (above) instead of forbidden.

### 4. `max(sharp, blended)` erodes convex rims: confirmed; the proposed cause is not the one

Edge distance (median distance of the mesh from the true edge, mm; the eval's `edge_dist_median`)
and the probes of the edge features, main / prev / now:

| feature | main | prev | now |
| --- | --- | --- | --- |
| thin_fins fin-0.6 | 0.409 (1/5) | 0.609 (1/5) | 0.486 (1/5) |
| thin_fins fin-1 | 0.256 (4/5) | 0.398 (3/5) | 0.393 (4/5) |
| thin_fins fin-1.5 / 2.5 | 0.065 / 0.085 (4/5, 5/5) | 0.077 / 0.116 (4/5, 4/5) | 0.077 / 0.114 (4/5, 4/5) |
| cup_rim_partial rim | 0.198 (9/16) | 0.275 (8/16) | 0.264 (8/16) |
| cylinder_r15_markers | 0.171 (6/7) | 0.259 (5/7) | 0.257 (5/7) |
| box_edges sharp / fillet-0.5 / chamfer-2 | 0.227 / 0.256 / 0.185 | 0.258 / 0.262 / 0.185 | 0.258 / 0.262 / 0.185 |
| shell_on_rim rim | 0.021 | 0.021 | 0.021 |
| dome_density_steps rim | 0.361 | 0.124 | 0.026 |
| **mean of the 41 edge features** | 0.277 | 0.271 | **0.268** |

So thin convex features (1 mm fins, curved ridges, the partly scanned rim) do come out rounder
(+0.06 to +0.14 mm); lips elsewhere close and the mean improves. Probes: thin_fins 14 → 13
(fin-2.5 5 → 4; it was 14 → 12). The reviewer's hypothesis, that the vertex projection does not
converge in two steps, is **refuted**: four projection steps give the same numbers (mean 0.221 vs
0.220, fin-1 0.393 vs 0.393, cup 0.268 vs 0.264). The rounding is in the grid: a corner just under
a narrow top that the blended field puts outside flips, and the cell moves down by up to one cell;
the projection restores the vertex position on the face, not the edge. Tried to limit it (all with
the new sparse rule, loops / probes / mean edge distance / fin-1):
- apply the blended field only where the sheet's own points are further than 0.5 or 0.75 spacings
  from the corner (a "gate"): loops 558 / 575, probes 910 / 911, edge 0.215 / 0.211, fin-1 0.458 /
  0.469 (cylinder and cup rims recover, thin fins get worse, relief_fine 5 → 6 / 10 loops);
- take only the sign of the blended field (a small fixed value instead of its value): edge 0.230
  against 0.234 (previous sparse rule), fin-1 0.372 against 0.398: hardly a change;
- apply it only within a quarter / half / one spacing of the sharp surface: relief pit 0.39 mm;
- no smoothing of the blended normals (below): fin-1 0.335, cup 0.2, but the relief test fails.
None is better on both counts; the default stays at the plain maximum and the limitation is
documented at `Field::rounded`. Users who want sharp thin fins can set `round_convex_edges: false`
(loops go back to main's, edge distances to main's).

### 5. `nt` changes meaning with `round_convex_edges`: confirmed, separated

`field_points` smoothed `nt` (the blended normals) when the setting was on, and `nt` is also the
tangential test's normal, so which corners are known shifted independently of the maximum. Measured
effects on all 30 scenes (previous sparse rule; loops / probes (brief+other) / mean edge distance of
the 12 sensitive features / fin-0.6, fin-1):

| config | loops | probes | edge | fins |
| --- | --- | --- | --- | --- |
| main | 747 | 908 + 1132 | 0.211 | 0.409, 0.256 |
| `nt` smoothed only (no maximum, no sparse) | 771 | 909 + 1132 | 0.208 | 0.409, 0.324 |
| sparse only (`nt` smoothed) | 565 | 909 + 1132 | 0.195 | 0.404, 0.324 |
| maximum only (`nt` smoothed, no sparse) | 652 | 913 + 1136 | 0.250 | 0.609, 0.398 |
| both, `nt` smoothed (prev) | 463 | 914 + 1136 | 0.234 | 0.609, 0.398 |
| both, `nt` unsmoothed | 450 | 916 + 1136 | 0.208 | 0.440, 0.335 |

So smoothing costs edge sharpness and nothing else, but the relief test (pit after smoothing)
needs the smoothed blended field (0.197 mm with it, 0.2105 without, limit 0.2). Fix: a separate
array `PointGrid::nb` (smoothed copy, used by `Field::rounded` only) and `nt` back to what it is on
main. New test `which_corners_are_known_does_not_depend_on_round_convex_edges` (38 475 corners
round the sparse-sided plate: the known set is identical with the setting on and off). With the new
sparse rule: `nt` and `nb` smoothed 539 loops / edge 0.231 / fins 0.597, 0.398; both raw 541 /
0.201 / 0.423, 0.335 (relief test fails); **only `nb` smoothed (now) 546 / 0.220 / 0.486, 0.393**.
Documented at `SurfaceConfig::round_convex_edges`.

### 6. Cost: partly

`Field::rounded` now returns the sharp value without the second field evaluation where the sharp
field is more than 0.35 kernel radii (about a cell) outside. Output identical in every metric
(probes, loops, rms, edge numbers; the vertices differ in the last float digits), 22.5 → 21.7 s for
the 30 scenes (-4 %); thresholds 0.2 and 0.35 gave the same. Total Reconstruct time now 21.5 s
against main's 20.3 s (+6 %; prev +9 %). Skipping corners *inside* is not possible: the blended
field flips them at narrow ridges (relief pit 0.39 mm with a depth limit).

### Opening widths, now against main

holes-1.5 1.406 mm, open 96/99 (main 1.397, open 95/99); holes-3 3.108 (3.099); louvres 2.135
(2.093, +0.042); flat_vents slots 1.535 / 2.023 / 3.041 / 4.046 / 5.992 (1.517 / 2.040 / 3.036 /
4.003 / 5.989); plate screw holes 3.358 / 3.311 / 4.608 / 4.726 (3.330 / 3.292 / 4.627 / 4.626:
hole-4 +0.10 as before); shell screw_hole-2 3.327 (3.292); shell_on_rim 3.227 / 3.024 (3.223 /
3.037). Pilots: plate boss-1 2.900 (2.959), boss-2 2.618 (2.585), boss-3 2.849 (2.813); shell
boss-2 2.823 (2.531; 0/4 probes passed in both, one extra surface in both). The grille's
widening of the first version (1.420) is gone: the blended normals are no longer smoothed into
the tangential test.

### New and changed tests

- `implicit_tests::corners_just_past_a_convex_edge_are_outside` (tightened, 1).
- `implicit_tests::sparse_faces_do_not_bridge_gaps_in_a_dense_sheet` (2; fails on `bcf4f29`).
- `implicit_tests::sparse_faces_are_meshed_between_their_points_and_a_pitch_past_their_border` (2;
  85 of 85 corners over a 1.4 mm-pitch strip known, 14 without the setting).
- `implicit_tests::two_sparse_points_make_a_corner_known_only_on_one_sheet` (3).
- `implicit_tests::which_corners_are_known_does_not_depend_on_round_convex_edges` (5).
- `loops::tests::reconstruct_leaves_no_pinholes_along_convex_edges` limits now 5 / 3 / 3 / 56 for
  box_edges / flat_markers / relief_fine / cup_rim_partial (main 6 / 12 / 10 / 64; fails on main).

### Test counts

`cargo test --release -p scancraft-mesh`: 113 passed, 0 failed, 3 ignored (diagnostics).
`cargo test --release --workspace` at the end: 652 passed, 0 failed, 21 ignored. No new warnings.
