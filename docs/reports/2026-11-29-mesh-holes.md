# Meshers: holes and slots stay open and keep their width (2026-11-29)

Branch `agent/j-20261128-230650-0970`, based on `cbdf027`. Task: `docs/open-issues.md` §2.5 item 3 (and
7, the pilots): Reconstruct closed or narrowed small openings, Make Solid kept them open but narrow.
All numbers are from the 30 synthetic scenes (`crates/scancraft-synth`, generated with
`synth_scenes`), run with `synth_eval --truth-isolation --no-align` (label isolation, the app's
defaults otherwise). "Before" = `cbdf027`, "after" = `f0c0974` (HEAD). Probe counts are the
`truth.json` probes passed; widths are the median at mid-thickness of the stations the evaluation
measures (`open a/b` = stations whose axis line is clear, only printed when not all).

## 1. Causes found

**Make Solid** (`solid.rs`, `solid/poisson.rs`). Measured on perfect data (a 2 mm plate with
scanned bores, `tests_openings.rs`): a 1.5 mm hole came out 1.15 mm wide at mid-thickness, a 1.5 mm
slot 1.37 mm. The data is right (wall points sit within 0.04 mm of the truth); the solve is the
cause. The Poisson normal field is smoothed (`smooth_sharp/measured`), the surface is smoothed again
(`smooth_surface`), and the bore wall, a concave surface of radius ≤ 0.75 mm, is pulled in by 0.1-0.25 mm.
Switching individual stages off or changing them did not fix it (unit-test plate, 1.5 mm hole,
mean width): no surface smoothing 1.22, no normal-kernel smoothing 1.31, both off 1.39, screening
0 / 3 / 10: 1.12 / 1.19 / 1.24, area radius 0.5 mm: closes it (5.7), cell 0.2 mm: 1.39 (at about
8x the cells). The prep stages (strays, off-surface) cost 0.02-0.08 mm. So the remaining bias is in
the solve itself, and the fix is to put the vertices back onto the data after the smoothing.

**Reconstruct** (`implicit.rs`), three causes:
1. `dense_layers` (the "sparse layer between two faces" filter) stacks layers along the common
   normal axis. A bore or slot wall faces across that axis and sits between the top and bottom
   faces, so it looked like a sparse layer: 8 419 of 21 976 grille points were dropped, 20 of 20
   points of a 1.5 mm hole's wall, and the wall points also counted as "a layer" against the face
   points round the hole.
2. The normal refit used every neighbour facing the same half-space. At a bore wall that includes
   the top and bottom face points, so the normal tilts 25-45° towards the face, and the field puts
   the wall up to 0.25 mm into the opening.
3. Without wall points the sheet's tangent-plane extrapolation spans every opening narrower than
   about the support radius (2.1 mm at the default detail 3): the grid corners over a hole are inside
   the face's sheet.

## 2. What changed (per commit)

| Commit | Change |
| --- | --- |
| `87be2de` | `synth_eval`: `--clean-input` (= `--truth-isolation --drop-strays --fault-free`), `--detail X`, comma separated scene filters. `--fault-free` rescans the scene in memory without depth bias, offset and pose error. |
| `aa59e13` | Make Solid: `SolidConfig::project_detail` (3) / `project_max_mm` (0.5) / `project_site_fade_mm`: after the feature smoothing the measured vertices are projected onto the RIMLS surface of the cleaned measured samples (`implicit::DataSurface`, support 3 point spacings, at least 2 cells). Tests `round_holes_through_a_plate_keep_their_diameter_at_mid_thickness`, `through_slots_keep_their_width_at_mid_thickness` (both fail with the projection off: 1.15 / 1.37 mm), `projection_onto_the_data_leaves_marker_sites_as_good`. `make_solid_fills_a_marker_site_with_the_surface_curvature` now runs with the projection off (see 6). New example `synth_solid_samples`. |
| `710406b` | Reconstruct: layers are only sheets facing along the stacking axis, a point facing across it stays when it lies on a sheet of its own (`wall_sheet`); field normals from neighbours within 60° (`REFIT_FACING`), the blended ones kept for the tangent test only (`PointGrid::nt`); free-space test (`SurfaceConfig::free_space`, default on): a grid corner the field puts inside a sheet but that lies in front of cross-facing points standing behind the sheet (bore, side face past a convex edge) is outside. Tests `reconstruct_keeps_holes_with_scanned_bores_open` (fails on the old mesher: 0 of 4 holes open), `reconstruct_keeps_slots_open_at_their_width` (guard, passes on the old one), `reconstruct_free_space_does_not_cut_a_concave_corner`. |
| `80619ee` | Review fixes. Free-space test: inside a thin wall only what lies between its faces counts (a floor on the far side of a fin no longer cuts a cavity into the fin's foot), the sheet's own points must stop short of the corner, the side is the nearest counted point's normal. Projection only where the solve is off the data by more than the local scatter (a fit residual about a local quadric), no fade at marker sites by default, vertices already refined onto sharp scans are skipped. Test `reconstruct_free_space_leaves_a_fin_on_a_floor_solid` (31 of 35 probes wrong before the fix, 11 with the test off, 11 after). |
| `f0c0974` | Free-space "sheet stops short" distance from half to a quarter spacing (1.5 mm grille holes 1.18 → 1.40 mm, fin cases unchanged). |

## 3. Results, the 12 scenes of the brief (label isolation)

### 3.1 Openings (median width at mid-thickness, mm; probes passed in brackets)

| Scene / feature | true | Reconstruct before | after | Make Solid before | after |
| --- | --- | --- | --- | --- | --- |
| perforated_grille holes-1.5 | 1.5 | 0.52, open 6/99 (103/198) | 1.40, open 95/99 (137/198) | 1.00 (103/198) | 1.48 (195/198) |
| perforated_grille holes-3 | 3.0 | 2.80, open 30/36 (32/73) | 3.10 (73/73) | 2.72 (72/73) | 3.04 (73/73) |
| perforated_grille louvres | 2.0 | 1.76, open 13/18 (7/12) | 2.09, open 17/18 (7/12) | 1.84 (12/12) | 2.01 (12/12) |
| flat_vents slot-1.5 | 1.5 | 1.10, open 2/5 (8/14) | 1.51 (12/14) | 1.32 (10/14) | 1.60 (10/14) |
| flat_vents slot-2 | 2.0 | 1.86, open 4/5 (7/14) | 2.04 (10/14) | 1.88 (12/14) | 2.12 (11/14) |
| flat_vents slot-3 | 3.0 | 2.79 (7/14) | 3.04 (11/14) | 2.91 (12/14) | 3.10 (11/14) |
| flat_vents slot-4 | 4.0 | 3.77 (10/14) | 4.00 (11/14) | 3.92 (12/14) | 4.12 (12/14) |
| flat_vents slot-6 | 6.0 | no walls (7/14) | 5.99 (10/14) | 5.92 (12/14) | 6.11 (12/14) |
| plate_screws_bosses_ribs screw_hole-1 | 3.2 | no walls (2/3) | 3.33 (2/3) | 2.97 (2/3) | 3.32 (2/3) |
| plate_screws_bosses_ribs screw_hole-2 | 3.2 | no walls (1/3) | 3.29 (2/3) | 2.96 (2/3) | 3.29 (2/3) |
| plate_screws_bosses_ribs screw_hole-3 | 4.5 | no walls (1/3) | 4.63 (2/3) | 4.29 (2/3) | 4.61 (3/3) |
| plate_screws_bosses_ribs screw_hole-4 | 4.5 | 4.58 (1/3) | 4.63 (2/3) | 4.26 (2/3) | 4.57 (3/3) |
| plate_screws_bosses_ribs boss-1 | 2.5 | 3.00 (4/4) | 2.96 (4/4) | 2.38 (3/4) | 2.66 (4/4) |
| plate_screws_bosses_ribs boss-2 | 2.5 | 2.16, 2 caps (2/5) | 2.58 (5/5) | 2.40, 2 caps (2/5) | 2.42, 2 caps (3/5) |
| plate_screws_bosses_ribs boss-3 | 2.5 | 2.73 (3/4) | 2.81 (2/4) | 2.44 (3/4) | 2.65 (3/4) |
| shell_two_pass screw_hole-1 | 3.2 | 2.88 (1/3) | no walls (3/3) | 3.89 (3/3) | 3.65 (3/3) |
| shell_two_pass screw_hole-2 | 3.2 | 2.96 (3/3) | 3.32 (3/3) | 3.42 (3/3) | 3.62 (3/3) |
| shell_two_pass boss-1 | 2.5 | none, 1 caps (1/4) | none, 1 caps (1/4) | 2.07, 3 caps (0/4) | 2.56, 3 caps (0/4) |
| shell_two_pass boss-2 | 2.5 | none, 1 caps (1/4) | 2.53, 1 caps (0/4) | 1.98, 3 caps (0/4) | 2.55, 3 caps (0/4) |
| shell_on_rim screw_hole-1 | 3.2 | 2.24 (1/3) | 3.22 (3/3) | 2.55 (2/3) | 3.17 (2/3) |
| shell_on_rim screw_hole-2 | 3.2 | 1.58, open 0/1 (0/3) | 3.04 (3/3) | 2.96 (3/3) | 3.27 (3/3) |

Pilots: Reconstruct's through pilot (boss-2 of the plate) is no longer capped (2.16 mm and 2 extra
surfaces → 2.58, 5/5 probes). Make Solid still caps the pilots (2 extra surfaces on the plate's
boss-2, 3 on the shell's two bosses): not addressed, see 6.

### 3.2 Probes, topology and times on the 12 scenes

Boundary loops are Reconstruct's open edges (lower is better; truth: the part's own); genus is Make
Solid's (watertight in every scene, before and after).

| Scene | Reconstruct probes before -> after | rms mm | loops | s | Make Solid probes before -> after | rms mm | genus | s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| box_edges | 10 -> 11 / 33 | 0.033 -> 0.031 | 18 -> 8 | 0.5 -> 0.7 | 8 -> 22 / 33 | 0.036 -> 0.020 | 0 -> 0 | 5.3 -> 7.4 |
| cylinder_r15_markers | 59 -> 59 / 61 | 0.025 -> 0.023 | 14 -> 13 | 0.3 -> 0.3 | 53 -> 60 / 61 | 0.065 -> 0.045 | 0 -> 0 | 1.9 -> 2.6 |
| dome_r60_markers | 81 -> 81 / 93 | 0.015 -> 0.015 | 5 -> 5 | 0.2 -> 0.3 | 78 -> 84 / 93 | 0.063 -> 0.048 | 0 -> 0 | 3.3 -> 3.9 |
| dome_r60_noise_005 | 83 -> 83 / 93 | 0.030 -> 0.030 | 5 -> 5 | 0.3 -> 0.3 | 41 -> 61 / 93 | 0.096 -> 0.069 | 0 -> 0 | 4.4 -> 4.4 |
| flat_markers | 81 -> 80 / 85 | 0.037 -> 0.039 | 9 -> 15 | 0.5 -> 0.5 | 81 -> 81 / 85 | 0.051 -> 0.045 | 0 -> 0 | 8.0 -> 9.0 |
| flat_vents | 78 -> 97 / 122 | 0.093 -> 0.075 | 102 -> 56 | 2.3 -> 2.9 | 93 -> 91 / 122 | 0.070 -> 0.071 | 5 -> 5 | 9.5 -> 12.0 |
| perforated_grille | 142 -> 217 / 283 | 0.110 -> 0.111 | 221 -> 59 | 0.9 -> 1.3 | 187 -> 280 / 283 | 0.070 -> 0.033 | 141 -> 141 | 4.4 -> 5.4 |
| plate_screws_bosses_ribs | 63 -> 67 / 75 | 0.080 -> 0.076 | 162 -> 121 | 1.4 -> 1.8 | 66 -> 70 / 75 | 0.063 -> 0.051 | 5 -> 5 | 7.4 -> 8.9 |
| relief_fine | 35 -> 35 / 53 | 0.044 -> 0.046 | 9 -> 15 | 0.2 -> 0.3 | 36 -> 44 / 53 | 0.061 -> 0.056 | 0 -> 0 | 5.9 -> 7.3 |
| shell_on_rim | 69 -> 74 / 81 | 0.028 -> 0.026 | 3 -> 3 | 0.7 -> 1.1 | 73 -> 74 / 81 | 0.069 -> 0.056 | 2 -> 2 | 8.7 -> 10.9 |
| shell_two_pass | 74 -> 73 / 135 | 0.128 -> 0.130 | 110 -> 127 | 2.9 -> 3.7 | 24 -> 25 / 135 | 0.130 -> 0.132 | 2 -> 2 | 16.2 -> 18.8 |
| thin_fins | 14 -> 14 / 20 | 0.104 -> 0.086 | 59 -> 56 | 0.4 -> 0.5 | 15 -> 16 / 20 | 0.068 -> 0.050 | 8 -> 8 | 2.8 -> 3.3 |
| **total** | **789 -> 891 / 1134** | | | | **755 -> 908 / 1134** | | | |

Run times (4-core worker, runs one scene at a time): Reconstruct +0-60 % (vents 2.3 → 2.9 s, shell on rim 0.7 → 1.1 s), Make Solid +10-40 % (box edges 5.3 → 7.4 s, two-pass shell 16 → 19 s). The base timings may have been taken while something else ran on the machine.

### 3.3 The other 18 scenes (not part of the brief, hold-out check)

The "before" run of these overlapped with the reviewers' builds, so its Make Solid times are not
comparable (ignore the seconds columns); probes and loops are.

| Scene | Reconstruct probes before -> after | rms mm | loops | s | Make Solid probes before -> after | rms mm | genus | s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ball_r15_marker_holes | 3 -> 5 / 72 | 0.061 -> 0.066 | 9 -> 9 | 1.4 -> 0.2 | 30 -> 34 / 72 | 0.092 -> 0.073 | 0 -> 0 | 18.3 -> 3.9 |
| ball_r15_markers | 46 -> 47 / 72 | 0.056 -> 0.059 | 13 -> 11 | 0.9 -> 0.2 | 30 -> 43 / 72 | 0.065 -> 0.059 | 0 -> 0 | 9.8 -> 2.5 |
| cup_rim_partial | 62 -> 60 / 70 | 0.052 -> 0.042 | 34 -> 85 | 1.9 -> 1.4 | 60 -> 69 / 70 | 0.045 -> 0.035 | 0 -> 0 | 22.0 -> 7.5 |
| cylinder_r15_marker_holes | 6 -> 6 / 61 | 0.021 -> 0.018 | 12 -> 11 | 0.8 -> 0.2 | 47 -> 51 / 61 | 0.066 -> 0.048 | 0 -> 0 | 17.2 -> 3.5 |
| cylinder_r65_marker_holes | 5 -> 5 / 70 | 0.021 -> 0.017 | 10 -> 11 | 2.2 -> 0.6 | 68 -> 70 / 70 | 0.044 -> 0.034 | 0 -> 0 | 38.1 -> 12.2 |
| cylinder_r65_markers | 69 -> 69 / 70 | 0.027 -> 0.025 | 12 -> 13 | 1.5 -> 0.8 | 68 -> 70 / 70 | 0.046 -> 0.035 | 0 -> 0 | 21.9 -> 8.1 |
| dome_density_steps | 93 -> 93 / 99 | 0.013 -> 0.013 | 10 -> 11 | 0.5 -> 0.3 | 57 -> 68 / 99 | 0.078 -> 0.067 | 0 -> 0 | 15.7 -> 4.4 |
| dome_r60_marker_holes | 9 -> 9 / 93 | 0.009 -> 0.009 | 8 -> 8 | 0.8 -> 0.2 | 84 -> 92 / 93 | 0.061 -> 0.053 | 0 -> 0 | 11.9 -> 5.7 |
| dome_r60_noise_002 | 93 -> 93 / 93 | 0.013 -> 0.013 | 5 -> 5 | 0.8 -> 0.3 | 73 -> 83 / 93 | 0.066 -> 0.054 | 0 -> 0 | 18.1 -> 4.2 |
| dome_r60_noise_010 | 82 -> 82 / 93 | 0.035 -> 0.035 | 5 -> 5 | 1.0 -> 0.2 | 64 -> 72 / 93 | 0.070 -> 0.070 | 0 -> 0 | 11.5 -> 3.8 |
| flat_laser_strays | 84 -> 82 / 86 | 0.049 -> 0.051 | 18 -> 21 | 2.3 -> 0.9 | 59 -> 77 / 86 | 0.074 -> 0.033 | 0 -> 0 | 14.8 -> 6.2 |
| flat_marker_holes | 8 -> 7 / 85 | 0.026 -> 0.032 | 12 -> 13 | 1.2 -> 0.4 | 39 -> 41 / 85 | 0.043 -> 0.029 | 0 -> 0 | 17.8 -> 11.0 |
| flat_plain | 9 -> 9 / 13 | 0.030 -> 0.031 | 14 -> 14 | 0.6 -> 0.5 | 7 -> 7 / 13 | 0.044 -> 0.029 | 0 -> 0 | 7.3 -> 5.5 |
| flat_two_pass_offset | 22 -> 21 / 90 | 0.083 -> 0.086 | 13 -> 13 | 0.5 -> 0.4 | 85 -> 86 / 90 | 0.052 -> 0.048 | 0 -> 0 | 10.6 -> 8.4 |
| flat_two_pass_tilt | 41 -> 41 / 90 | 0.129 -> 0.128 | 12 -> 13 | 0.5 -> 0.4 | 51 -> 53 / 90 | 0.095 -> 0.087 | 0 -> 0 | 9.2 -> 8.5 |
| grazing_cylinder_r30 | 42 -> 42 / 50 | 0.037 -> 0.037 | 2 -> 3 | 0.2 -> 0.3 | 31 -> 32 / 50 | 0.067 -> 0.056 | 0 -> 0 | 2.3 -> 2.7 |
| saddle_marker_holes | 5 -> 5 / 77 | 0.027 -> 0.026 | 44 -> 41 | 0.4 -> 0.6 | 62 -> 62 / 77 | 0.041 -> 0.034 | 0 -> 0 | 12.0 -> 14.5 |
| saddle_markers | 53 -> 53 / 77 | 0.048 -> 0.044 | 32 -> 35 | 0.8 -> 0.9 | 54 -> 55 / 77 | 0.052 -> 0.044 | 0 -> 0 | 9.0 -> 9.8 |
| **total** | **732 -> 729 / 1361** | | | | **969 -> 1065 / 1361** | | | |

## 4. Support radius / detail experiment (clean-step.md §4, last paragraph)

Input: label isolation, laser strays dropped by label, pass faults removed (`--clean-input`);
Reconstruct only, `--detail` 3 (app default), 2.35, 2, 1.75 on 10 scenes (grille, vents, plate,
relief, dome noise 0.05, dome markers, box, fins, shell two pass, cylinder R15). "kept" is the
share of the true relief height, then probes passed; loops are boundary loops (grille / relief /
dome noise 0.05).


**base** (Reconstruct, clean input)

| detail | perfor holes-1.5 | perfor holes-3 | perfor louvres | flat slot-1.5 | flat slot-3 | plate screw_hole-1 | relief emboss | relief engrave | relief bumps | relief stripe | probes (10 scenes) | loops grille / relief / dome noise | s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 3 | 0.52 o6/99 | 2.80 o30/36 | 1.76 o13/18 | 0.73 o3/5 | 2.66 | - | 41% 0/5 | 20% 0/3 | 19% 0/6 | 74% 6/6 | 678/968 | 221 / 9 / 5 | 14.4 |
| 2.35 | - o0/99 | 1.74 o13/36 | 1.39 o8/18 | 1.37 | 2.91 | - o0/1 | 43% 0/5 | 24% 0/3 | 21% 0/6 | 75% 6/6 | 677/968 | 71 / 4 / 5 | 18.3 |
| 2 | - o0/99 | 2.37 o26/36 | 1.77 o14/18 | 1.37 | 2.92 | - o0/1 | 42% 0/5 | 24% 0/3 | 22% 0/6 | 75% 6/6 | 698/968 | 45 / 7 / 5 | 17.2 |
| 1.75 | - o0/99 | 2.85 | 1.98 | 1.41 | 2.94 | 2.57 | 42% 0/5 | 23% 0/3 | 22% 0/6 | 74% 6/6 | 731/968 | 17 / 9 / 5 | 11.0 |

**after** (Reconstruct, clean input)

| detail | perfor holes-1.5 | perfor holes-3 | perfor louvres | flat slot-1.5 | flat slot-3 | plate screw_hole-1 | relief emboss | relief engrave | relief bumps | relief stripe | probes (10 scenes) | loops grille / relief / dome noise | s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 3 | 1.40 o95/99 | 3.10 | 2.09 o17/18 | 1.43 o4/5 | 2.96 | 3.27 | 42% 0/5 | 20% 0/3 | 19% 0/6 | 74% 6/6 | 782/968 | 59 / 15 / 5 | 12.6 |
| 2.35 | 1.34 o93/99 | 3.02 | 2.14 | 1.47 | 2.99 | 3.23 | 43% 0/5 | 29% 0/3 | 22% 0/6 | 75% 6/6 | 777/968 | 52 / 7 / 5 | 17.5 |
| 2 | 1.23 o71/99 | 2.96 | 2.12 | 1.49 | 3.00 | 3.09 | 43% 0/5 | 30% 0/3 | 22% 0/6 | 72% 6/6 | 736/968 | 20 / 9 / 5 | 9.5 |
| 1.75 | 1.22 o85/99 | 2.97 | 2.15 | 1.50 | 3.00 | 3.08 | 43% 0/5 | 32% 0/3 | 22% 0/6 | 72% 6/6 | 756/968 | 10 / 6 / 5 | 9.4 |

Conclusions:
* **Old meshers**: a smaller radius helps a little but does not fix the 1.5 mm holes: at every detail
  from 3 to 1.75 they stay closed at all 99 stations (no wall to measure, `-`). The 3 mm holes and the
  louvres only come right at 1.75 (2.85 mm, 1.98 mm); probes 678 → 731 of 968.
* **After the fixes**: the openings are right at detail 3 (782 of 968 probes, grille loops 59) and
  smaller radii are *worse* (736-777; the 1.5 mm holes narrow again to 1.22-1.34 mm and are open at
  only 71-93 of 99 stations). The grille's boundary-loop count keeps falling (59 → 10), but the
  probes do not gain.
* **Relief is not limited by the support radius**: emboss 41-43 %, engraving 20 → 32 %, bumps 19-22 %,
  stripe 72-75 % kept at every radius with clean input. The 0.25 mm spacing and 0.7 mm marching cell
  flatten it (cell size is the next thing to test); the default detail therefore stays at 3.
* Defaults changed: none for `detail` (evidence says no). `free_space` (on) and the Make Solid projection
  (on) are new defaults, justified by §3.

## 5. Reviewer findings (two fresh-context reviewers on the diff `cbdf027..710406b`) and verdicts

| # | Finding | Verdict |
| --- | --- | --- |
| C1 | Free-space test cuts a cavity into the foot of 0.6-1.5 mm fins standing on a floor (31/35 probes wrong with the test on, 11 off). | **Confirmed** (reproduced), fixed in `80619ee`, test added. A residual remains: fins whose ends are not scanned show 6-13 perforated stations of 1092 (0.4-0.8 mm fins) — open. |
| C2 | Hole/slot tests assert only the mean width. | **Confirmed**, worst-station bounds added (0.45 / 0.6 mm; loose, single 1.5 mm holes still spread ±0.5 mm). |
| C3 | Mean wall normal of both slot walls cancels. | **Confirmed**, fixed (nearest counted point's normal). |
| C4 | Projection ignores scan trust (sharp scans, weights). | **Partly fixed**: vertices put onto the sharp scans are skipped; scan weights are still not used by the projection. Open. |
| C5 | `scatter` unsolvable for a one-wide strip. | **Confirmed**, fixed (regularisation on all coefficients; no residual is taken as no evidence). |
| C6 | Performance (per-vertex allocation, refit sweeps). | Allocation and the double refit sweep fixed; `free_space` still repeats a neighbour search on negative corners only. Not measured as a bottleneck (Reconstruct +0-40 %). |
| C7 | `wall_sheet` (2 neighbours) is easy to meet; depth-edge veils might survive. | **Not verified** (hypothesis, no such strays in the synthetic scenes). Open. |
| C8 | Marker-site test weakened by running with the projection off; slot guard passes on the old code. | **True, intended and documented** in the test comments; replaced by a relative test with the projection on. |
| R1 | Free-space holes in thin fins. | Same as C1. |
| R2 | New small holes along convex edges and rims in Reconstruct (cup rim 34 → 85 loops, flat_markers 9 → 15, relief 9 → 15, shell two pass rim). | **Confirmed.** Cause: the sharp 60° refit (not the free-space test: switching it off leaves them). Tried: restricting the sharp refit to wall points (loses the slot widths again, vents 0.2-0.45 mm narrow), loosening the cone, other off-sheet distances — none kept both. **Open problem**, see 6. |
| R3 | Projection makes marker sites on tight curves less accurate (2 mm fade). | **Confirmed**; the fade is off by default now and sites are better than before the change (cylinder_r15 53 → 60, dome 78 → 84 of 61/93 probes). |
| R4 | Projection puts noise back (tilt p95 0.58 → 1.79° at noise 0.025 mm). | **Confirmed**, fixed by the scatter gate: 0.58 → 0.59° (reviewer's probe, 0.06 and 0.09 mm noise unchanged within 0.1°). |
| R5 | A test was moved off the default config. | See C8. |
| R6 | Thresholds look tuned to the synthetic scenes. | **True** (margins 0.25 spacing, cone 3, refit 0.5, scatter 0.1 mm, move 0.5 mm). No real-scan data was available here; the real-data end-to-end test is ignored. Open. |

## 6. Open problems

* **Reconstruct leaves new tiny holes along convex edges, plate rims and relief edges** (loop counts above:
  cup rim 34 → 85, flat_markers 9 → 15, relief_fine 9 → 16, shell two pass 110 → 127; probes
  nearly unchanged, rim probes of the cup 62 → 60). They come from the narrower field normals
  that make slot walls right. Next idea: decide the refit neighbourhood by whether the point's
  sheet is bounded on both sides by the opposite faces (a bore) rather than by angle.
* Make Solid caps the screw-boss pilots (2-3 extra surfaces) — untouched, no cause found here.
* Reconstruct `shell_two_pass` hole 1: "no walls" (the hole is open but the walls are not meshed
  there); bosses of the shell: pilot recess is not found.
* Relief flattening (§4): not the support radius; cell size and the point spacing are the candidates.
* Fin ends not scanned: a few perforations (C1).
* Make Solid slots in the vent plate now come out 0.1 mm *wide* (slot 1.5 → 1.60, 2 → 2.12, 4 → 4.12;
  the grille's 1.5 mm holes are 1.48, the louvres 2.01). Cause not investigated (the plate there has
  two passes 0.1 mm apart; the width measure is the same as before).
* Not verified: real scanner data (the real-data end-to-end test needs local data and is ignored here),
  the GUI/app (nothing in `apps/` changed; `SurfaceConfig` is built with `..Default::default()`
  there, so Reconstruct in the app gets `free_space` on), memory use on large clouds (the projection builds a
  second point grid).

## 7. How to rerun

```bash
export CARGO_TARGET_DIR=$HOME/target
cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth        # ~15 min on 4 cores
# before = a checkout of cbdf027 built separately, after = this branch
cargo run --release -p scancraft-synth --example synth_eval -- $HOME/synth $HOME/eval/after \
  perforated_grille,flat_vents,plate_screws_bosses_ribs,shell_two_pass,shell_on_rim,dome_r60_markers,dome_r60_noise_005,cylinder_r15_markers,relief_fine,box_edges,thin_fins,flat_markers \
  --truth-isolation --no-align
# detail experiment (Reconstruct only)
cargo run --release -p scancraft-synth --example synth_eval -- $HOME/synth $HOME/eval/d2 <scenes> --clean-input --no-align --no-solid --detail 2
# Make Solid's samples of one scene (for looking at what the solve gets near a feature)
cargo run --release -p scancraft-synth --example synth_solid_samples -- $HOME/synth/perforated_grille out.ply
cargo test --release -p scancraft-mesh -p scancraft-synth   # mesh 96 passed, synth 27 passed / 3 ignored
cargo test --release --workspace                            # 600 passed, 0 failed, 16 ignored
```
The unit tests of this work are in `crates/scancraft-mesh/src/solid/tests_openings.rs`.
