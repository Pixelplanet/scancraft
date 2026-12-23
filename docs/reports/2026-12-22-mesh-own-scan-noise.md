# Meshes at ScanCraft's own scan noise (2026-12-22)

Branch `agent/j-20261222-090129-4046`, base `dev` at `75af5a9`. The final evaluation ran on `83dbd95`; the
commits after it up to the review touch the app's Remove Strays rule, tests, scene limits and notes, not the meshes.
What changed after the review, measured again, is in section 10.

## In short

- At our own scan noise the meshing tools threw away good surface. Several cleaning rules use fixed
  distances that fit Revo's smooth exports (0.03 mm of noise), not our scans (0.10-0.23 mm): they
  took the normal scatter of a face for a second layer, for strays or for a thin wall.
- The rules now measure how rough the scan is and widen those distances with it. A thin Full-field
  plate had 556 mm² of holes in Reconstruct; now it has none. A Full-field dome got a sheet and 16
  tunnels in Make Solid that do not exist; now it is one solid without tunnels. Full-field solids no longer
  sit 0.05 mm too far out.
- Screw bosses were cut off their plate in Make Solid, also on smooth scans. Fixed for every scan.
- On the 42 existing test scenes no number got worse (beyond the comparison's small tolerances), and the
  real Revo shell gives exactly the same meshes as before, byte for byte.
- One target is missed: on the laser box Reconstruct still lacks 1.5 % of the surface (1 % allowed), on steep side
  walls. **Merge** removes those points before the mesher sees them; that code was off limits here.
- Make Solid leaves more small holes through the 1.2 mm thin ribs of two Full-field parts than before
  (tunnels in the whole part: 8 instead of 3, and 7 instead of 6; 2 and 5 are real).
- **All of this is simulation**: errors average out to zero and the passes fit perfectly. Full-field
  at High Detail (0.3 mm) and mixed laser + Full-field parts were only touched by tests. The check on
  your own recordings still has to be done locally.

## 1. The new scenes

Eight scenes, `own_laser_{plate,dome,box,shell}` and `own_ff_{plate,dome,box,shell}`, use the parts,
views, stickers and checks of `plate_screws_bosses_ribs`, the R 60 dome, `box_edges` and
`shell_two_pass`. Every pass is built the way ScanCraft builds one: many frames that do not quite
agree, fused into surfels with observation counts. They have no table, strays, streaks, depth bias
or pass error, so whatever goes wrong comes from the scan noise and the settings.
(`box_edges` only has stickers on its table, so the box scenes have none.)

These scenes run with the settings the app chooses for such passes (`app_pipeline::app_settings`):

| | Laser, High Detail | Full-field, Standard | Imported scans (all old scenes) |
| --- | --- | --- | --- |
| Reconstruct cell / smoothing steps | 0.35 mm / 2 | 0.7 mm / 4 | 0.7 mm / 4 |
| Merge pitch / weight | 0.3 mm / 3 | 0.5 mm / 2 | 0.5 mm / 2 |
| Observations per point | counted | counted | 2 |

A test compares the copied rules with the app's source text and fails with a message when the app
changes them.

### Calibration

`realism::patch_spread`: at up to 1500 sampled points, normal = mean of the stored normals within
3 mm; neighbours = points facing the same side within 1 mm laterally and 3 mm along that
normal, at least 6; the median over the patches of the standard deviation and of the p5-p95 spread
along the normal. Sampled away from stickers and more than 3 mm from edges. The script behind the
published numbers is private, so this definition may differ from it in details.

| | Published | Reached (dome, top pass) | Share of points with a second layer (0.3 mm off within 0.5 mm) |
| --- | --- | --- | --- |
| Full-field, patch std | 0.21-0.26 mm | 0.232 mm | 43 % |
| Full-field, p5-p95 | 0.58-0.71 mm | 0.639 mm | |
| Laser, patch std | **not published**; 0.10 mm is the task's assumption | 0.100 mm | 11 % |
| Laser, p5-p95 | not published | 0.292 mm | |
| Revo-like dome, patch std | - | below 0.05 mm | |

With white noise only (no frame error, no part locked to the view) the spread is 0.066 mm
(Full-field) and 0.008 mm (laser): the disagreement of frames and views makes the spread, not the
noise of single points. The mean error along the true normal of all part points is below 0.02 mm
(tested), the median normal error below 15 deg (about 2 deg laser, 2-5 deg Full-field).

The frame-model numbers (`CaptureSpec`): laser 3 frames per view, frame error 0.09 mm / 0.03 deg,
white 0.016 mm, locked to the view 0.11 mm; Full-field 6 frames, 0.10 mm / 0.03 deg, 0.25 mm,
0.28 mm; the locked part has a correlation length of 0.55 mm. They were set on the plate and the
dome and frozen before any mesher result was looked at.

## 2. The new numbers

`p` is a sample of the true surface, `n` its outward normal, `t > 0` outside the part. A sample is
**scanned** when at least 3 part or sticker points facing the same way (cosine above 0.3) lie within
0.75 mm. Samples within `site_radius + 1 mm` of a sticker, on the sticker's own face, are left out:
sticker sites have checks of their own. A triangle's facing is its geometric normal's.

| Number | Meaning |
| --- | --- |
| `outer_p50_mm`, `outer_abs_p50_mm`, `outer_abs_p95_mm` | `t` of the outermost same-facing mesh crossing along `n` within 1 mm, over scanned samples with exactly one true surface within 1 mm: signed median, median and 95th percentile of the absolute value |
| `outer_no_mesh_share` | share of those samples without such a crossing |
| `lost_share` | share of all scanned samples, edges included, with no same-facing triangle within 1 mm |
| `lost_share_any` | the same over everything with any point within 0.75 mm (includes surface nobody scanned) |
| `inner_layer_share` | share of the outer samples with a second same-facing crossing 0.25 mm or more behind the first |
| `invented_area_mm2`, `invented_near_data_mm2` | mesh area more than 0.75 mm off the true surface; the second only near measured points |
| `open_hole_area_mm2` | area of the boundary loops that lie in measured surface; a loop whose crossing is further off than max(1 mm, half its radius) is an opening over something deeper and does not count |
| `data_abs_p50_mm` | the data's own error: median over the samples of the mean signed error of the merged points round them |

## 3. Baseline, before any mesher change

Measured with the Stage A code (`d0aad45`), whose mesher is `dev`'s.

| Scene | Mesh | signed p50 / abs p50 / p95 | no mesh % | lost % | lost any % | inner % | invented mm² | holes mm² | data mm | tight, parts, genus | failed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| own_ff_box | Reconstruct | +0.005 / 0.039 / 0.142 | 0.06 | 0.00 | 0.00 | 0.005 | 8 | 1 | 0.030 | no, 1, - | 6 |
| own_ff_box | Make Solid | +0.050 / 0.059 / 0.175 | 0.00 | 0.00 | 0.00 | 0.004 | 0 | 0 | 0.030 | yes, 1, 0 | 6 |
| own_ff_dome | Reconstruct | +0.005 / 0.042 / 0.134 | 0.00 | 0.00 | 3.19 | 0.000 | 23 | 0 | 0.029 | no, 1, - | 10 |
| own_ff_dome | Make Solid | +0.021 / 0.050 / 0.162 | 0.08 | 0.00 | 0.00 | 0.000 | 2157 | 0 | 0.029 | yes, 1, 16 | 7 |
| own_ff_plate | Reconstruct | +0.008 / 0.057 / 0.263 | 5.32 | 2.49 | 3.60 | 0.017 | 155 | 556 | 0.032 | no, 1, - | 8 |
| own_ff_plate | Make Solid | +0.054 / 0.065 / 0.277 | 0.06 | 0.00 | 1.14 | 0.000 | 0 | 0 | 0.032 | yes, 1, 6 | 12 |
| own_ff_shell | Reconstruct | +0.009 / 0.048 / 0.164 | 0.43 | 0.07 | 0.10 | 0.003 | 50 | 9 | 0.035 | no, 1, - | 14 |
| own_ff_shell | Make Solid | +0.053 / 0.065 / 0.218 | 0.04 | 0.01 | 0.02 | 0.000 | 0 | 0 | 0.035 | yes, 1, 3 | 15 |
| own_laser_box | Reconstruct | -0.001 / 0.038 / 0.151 | 8.83 | 1.49 | 2.11 | 0.000 | 2 | 341 | 0.024 | no, 1, - | 6 |
| own_laser_box | Make Solid | +0.002 / 0.033 / 0.144 | 0.01 | 0.00 | 0.00 | 0.002 | 0 | 0 | 0.024 | yes, 1, 0 | 6 |
| own_laser_dome | Reconstruct | +0.009 / 0.044 / 0.138 | 0.50 | 0.00 | 2.34 | 0.000 | 0 | 0 | 0.026 | no, 1, - | 8 |
| own_laser_dome | Make Solid | +0.004 / 0.028 / 0.105 | 0.00 | 0.00 | 0.14 | 0.000 | 4 | 0 | 0.026 | yes, 1, 0 | 2 |
| own_laser_plate | Reconstruct | -0.001 / 0.035 / 0.121 | 3.37 | 0.74 | 2.99 | 0.005 | 2 | 55 | 0.020 | no, 1, - | 8 |
| own_laser_plate | Make Solid | +0.005 / 0.024 / 0.129 | 0.76 | 0.23 | 1.46 | 0.028 | 3 | 0 | 0.020 | yes, 3, 9 | 8 |
| own_laser_shell | Reconstruct | +0.001 / 0.048 / 0.165 | 1.74 | 0.10 | 0.29 | 0.005 | 13 | 112 | 0.027 | no, 1, - | 13 |
| own_laser_shell | Make Solid | +0.002 / 0.032 / 0.147 | 0.36 | 0.07 | 0.22 | 0.020 | 6 | 0 | 0.027 | yes, 3, 4 | 12 |

Noise at each stage (`patch_spread`, mm). Merge does not lower it: the copies of a point it averages
come from the same frames.

| Scene | Passes: std (p5-p95) | Merged | Prepared | Points with a second layer, passes / merged |
| --- | --- | --- | --- | --- |
| own_ff_box | 0.223 (0.60), 0.222 (0.60) | 0.232 (0.64) | 0.230 (0.63) | 38, 36 / 49 % |
| own_ff_dome | 0.234 (0.64) | 0.230 (0.63) | 0.226 (0.62) | 43 / 42 % |
| own_ff_plate | 0.223 (0.61), 0.223 (0.61) | 0.224 (0.61) | 0.215 (0.59) | 44, 41 / 40 % |
| own_ff_shell | 0.221 (0.60), 0.222 (0.60) | 0.223 (0.61) | 0.218 (0.59) | 41, 38 / 44 % |
| own_laser_box | 0.085 (0.25), 0.093 (0.27) | 0.095 (0.27) | 0.092 (0.27) | 5, 11 / 13 % |
| own_laser_dome | 0.102 (0.30) | 0.099 (0.29) | 0.099 (0.29) | 11 / 10 % |
| own_laser_plate | 0.096 (0.28), 0.093 (0.27) | 0.094 (0.28) | 0.091 (0.27) | 12, 9 / 10 % |
| own_laser_shell | 0.096 (0.28), 0.095 (0.27) | 0.099 (0.28) | 0.098 (0.28) | 10, 8 / 11 % |

## 4. What went wrong, and where

Measured with `examples/synth_own_cause.rs`: it runs the app's Merge, Reconstruct and Make Solid on a
scene, compares every cleaning step's points before and after with the truth, and repeats the run with
one step switched off.

### True points dropped by each step

Each cell: points dropped (share of the cloud), how many of them lie within three standard deviations
of the true surface, their mean signed distance (mm), and what the step did to the mean error of the
whole cloud (mm). Points on stickers are only in the first number. Steps that drop less than 0.1 %
everywhere are left out ("isolated" in Merge drops nothing in any scene).

| Step | Scene | Before | After |
| --- | --- | --- | --- |
| merge: outliers | ff_box | 223 (0.56 %), 9, +0.05, -0.003 | same |
| merge: outliers | ff_dome | 302 (1.47 %), 27, +0.55, -0.010 | same |
| merge: outliers | ff_plate | 324 (0.70 %), 14, -0.24, -0.005 | same |
| merge: outliers | ff_shell | 871 (0.85 %), 25, -0.28, -0.003 | same |
| merge: outliers | laser_box | 1587 (3.19 %), 1561, -0.02, +0.001 | same |
| merge: outliers | laser_dome | 429 (1.35 %), 299, +0.04, -0.001 | same |
| merge: outliers | laser_plate | 1472 (2.07 %), 1104, +0.01, -0.000 | same |
| merge: outliers | laser_shell | 2584 (2.01 %), 2130, +0.03, -0.001 | same |
| prepare: off surface | ff_box | 342 (0.87 %), 337, +0.06, -0.000 | same |
| prepare: off surface | ff_dome | 104 (0.51 %), 91, -0.06, +0.000 | same |
| prepare: off surface | ff_plate | 473 (1.02 %), 423, +0.11, -0.001 | same |
| prepare: off surface | ff_shell | 1029 (1.01 %), 938, +0.01, -0.000 | same |
| prepare: off surface | laser_box | 252 (0.52 %), 158, +0.01, +0.000 | same |
| prepare: off surface | laser_dome | 111 (0.35 %), 56, +0.04, +0.000 | same |
| prepare: off surface | laser_plate | 430 (0.62 %), 245, -0.01, +0.000 | same |
| prepare: off surface | laser_shell | 509 (0.40 %), 324, +0.00, +0.000 | same |
| prepare: ghost layers | ff_plate | 474 (1.04 %), 319, +0.01, +0.000 | 473 (1.03 %), 318, +0.01, -0.000 |
| prepare: ghost layers | ff_shell | 1441 (1.42 %), 867, +0.01, +0.000 | 1442 (1.43 %), 868, +0.01, +0.000 |
| field: dense layers | ff_box | 4483 (11.47 %), 3933, +0.09, -0.013 | 8 (0.02 %), 1, -0.53, -0.000 |
| field: dense layers | ff_dome | 1390 (6.18 %), 1181, +0.05, -0.003 | 1 (0.00 %), 0, +0.00, +0.000 |
| field: dense layers | ff_plate | 16054 (32.83 %), 12808, +0.03, -0.006 | 106 (0.22 %), 46, -0.16, -0.001 |
| field: dense layers | ff_shell | 14321 (13.36 %), 12018, -0.03, -0.000 | 346 (0.32 %), 181, -0.27, -0.000 |
| field: dense layers | laser_box | 334 (0.70 %), 177, +0.05, -0.000 | 73 (0.15 %), 43, +0.01, -0.000 |
| field: dense layers | laser_dome | 158 (0.49 %), 44, +0.03, +0.000 | 28 (0.09 %), 1, +0.29, +0.000 |
| field: dense layers | laser_plate | 942 (1.32 %), 506, -0.01, +0.001 | 371 (0.52 %), 251, -0.03, +0.000 |
| field: dense layers | laser_shell | 1238 (0.94 %), 846, +0.03, -0.000 | 605 (0.46 %), 502, +0.01, -0.000 |
| field: outliers | ff_dome | 2 (0.01 %), 0, +0.00, +0.000 | 79 (0.34 %), 9, -0.14, +0.001 |
| field: outliers | ff_plate | 197 (0.60 %), 38, -0.15, -0.002 | 56 (0.11 %), 18, -0.08, -0.001 |
| field: outliers | laser_box | 96 (0.20 %), 66, -0.02, +0.000 | 129 (0.27 %), 72, -0.04, +0.000 |
| field: outliers | laser_dome | 314 (0.97 %), 166, -0.06, +0.001 | 411 (1.27 %), 207, -0.05, +0.001 |
| field: outliers | laser_plate | 290 (0.41 %), 201, +0.01, +0.000 | 466 (0.65 %), 216, +0.02, +0.000 |
| field: outliers | laser_shell | 488 (0.37 %), 297, +0.00, -0.000 | 671 (0.51 %), 329, -0.00, -0.000 |
| solid: isolated | ff_box | 72 (0.13 %), 1, +0.55, -0.001 | same |
| solid: isolated | ff_dome | 61 (0.29 %), 2, -0.00, -0.002 | same |
| solid: isolated | ff_plate | 162 (0.32 %), 0, +0.00, -0.003 | same |
| solid: isolated | ff_shell | 434 (0.36 %), 2, -0.01, -0.001 | same |
| solid: isolated | laser_plate | 158 (0.21 %), 89, +0.01, +0.000 | same |
| solid: isolated | laser_shell | 353 (0.25 %), 221, +0.02, +0.000 | same |
| solid: off surface | ff_box | 482 (0.90 %), 432, +0.06, -0.001 | same |
| solid: off surface | ff_dome | 122 (0.59 %), 109, -0.05, +0.000 | same |
| solid: off surface | ff_plate | 479 (0.96 %), 415, +0.14, -0.001 | same |
| solid: off surface | ff_shell | 1470 (1.22 %), 1247, -0.02, +0.000 | same |
| solid: off surface | laser_box | 230 (0.40 %), 138, +0.01, -0.000 | same |
| solid: off surface | laser_dome | 113 (0.34 %), 61, +0.06, -0.000 | same |
| solid: off surface | laser_plate | 398 (0.53 %), 217, +0.01, +0.000 | same |
| solid: off surface | laser_shell | 494 (0.35 %), 315, +0.00, +0.000 | same |
| solid: behind strays | ff_box | 3072 (5.79 %), 2898, -0.42, +0.028 | 13 (0.02 %), 1, -0.65, +0.000 |
| solid: behind strays | ff_dome | 1402 (6.81 %), 1118, -0.42, +0.033 | 6 (0.03 %), 0, +0.00, +0.000 |
| solid: behind strays | ff_plate | 2463 (5.00 %), 2047, -0.41, +0.024 | 266 (0.54 %), 218, +0.03, +0.000 |
| solid: behind strays | ff_shell | 5629 (4.74 %), 4905, -0.39, +0.020 | 738 (0.62 %), 561, +0.01, +0.001 |
| solid: behind strays | laser_box | 77 (0.13 %), 26, -0.11, +0.000 | same |
| solid: behind strays | laser_dome | 149 (0.45 %), 11, -0.15, +0.002 | same |
| solid: behind strays | laser_plate | 536 (0.72 %), 312, -0.02, +0.001 | same |
| solid: behind strays | laser_shell | 1155 (0.83 %), 833, -0.01, +0.001 | same |
| solid: rough layers | ff_box | 122 (0.24 %), 121, +0.03, +0.000 | 105 (0.20 %), 105, +0.01, +0.000 |
| solid: rough layers | ff_shell | 204 (0.18 %), 199, +0.02, +0.000 | 191 (0.16 %), 187, -0.01, +0.000 |
| solid: rough layers | laser_box | 236 (0.41 %), 217, +0.01, +0.000 | same |
| solid: rough layers | laser_shell | 315 (0.23 %), 305, +0.03, -0.000 | same |
| solid: ghost layers | ff_plate | 426 (0.91 %), 255, +0.00, -0.001 | 603 (1.23 %), 425, +0.01, -0.000 |
| solid: ghost layers | ff_shell | 1593 (1.41 %), 974, +0.12, -0.002 | 2069 (1.76 %), 1515, +0.08, -0.002 |

### Causes, in order of damage

1. **Reconstruct's layer filter took the scan's own outer points for a second layer**
   (`implicit.rs`, `dense_layers`). Its two distances are 0.4 and 0.6 point spacings (0.26 and
   0.39 mm), about one standard deviation of a Full-field cloud. It dropped 33 % of the
   Full-field plate and left 556 mm² of holes. This is the largest loss of surface.
2. **Merge's outlier filter drops true points on sparsely seen faces** (`scancraft-align`, off
   limits here). See "Open". It causes nearly all of what `own_laser_box` still loses.
3. **Make Solid's stray filter dropped the inner side of the surface** (`prep.rs`,
   `drop_behind_strays`, 0.4 mm): 7 % of the Full-field dome's points, on average 0.42 mm inside.
   Only inner points go, so the surface moved out by 0.03 mm in the cloud.
4. **Points with a wrong normal measured a wall that is not there** (`prep.rs`, `ThicknessMap`).
   The dome, scanned from one side only, got a 0.92 mm wall: Make Solid built a thin sheet with 16
   tunnels, and 2157 mm² of surface near the data that does not exist.
5. **Make Solid never put its surface onto a Full-field scan's data** (`solid.rs`,
   `project_to_data`): the scatter limit of 0.1 mm was exceeded everywhere.
6. **The 0.25 mm limit for a sticker's ring is a coin toss at Full-field noise**: Reconstruct left 2 of
   9 stickers on the dome and 1 of 10 on the shell.
7. **Make Solid took the foot of a screw boss for the hole a removed sticker leaves**, patched it and
   cut the boss off as a body of its own. This is not a noise fault: `dev` does the same to the clean
   `shell_two_pass` and `shell_three_pass` (3 bodies each).

### Suspected in the task, and not found

- `drop_off_surface` drops 0.3-1 % of the points. With the fixes in, leaving it out changes the median
  error by at most 0.0003 mm; `lost_share` only moves on `own_laser_plate` (0.69 -> 0.55 %). Its
  distance limit already follows the noise, so what it still takes are points with too few neighbours
  facing their way. Left as it is.
- `drop_ghost_layers` drops at most 1 % (the Full-field plate) and nothing in most scenes; leaving it
  out changes `lost_share` nowhere by more than 0.002 % once the layer filter is fixed.
- `STACK_GAP` (relief field off at "stacked" points): no difference worth naming in any scene.
- Reconstruct's own outlier pass (`field: outliers`) was not suspected, but costs `own_laser_plate` a
  part of its 0.69 % (0.27 % without it), again on sparsely seen faces. The scene is inside its target and the
  pass also removes real outliers (p95 grows without it), so it stays.
- `drop_covered_layers` (fixed 0.5 mm): letting it follow the noise where a laser pass covers a Full-field
  pass moved the median error from 0.0463 to 0.0462 mm. Not worth a change; taken back.
- Automatic sticker detection finds no stickers at our noise and takes no noise for one. All listed
  stickers were cut and patched, but for those in point 6 and one on `own_laser_shell`, which
  Make Solid keeps before and after.
- Scan corrections: Make Solid shifted `own_ff_shell`'s second pass by 0.037 mm (gone after fix 2) and
  `own_laser_box`'s by 0.014 mm / 0.04° (still there). There is no pass error in the scenes, so both are
  errors, but small ones.

## 5. The fixes

(Fixes 2 and 6 and the noise number were changed after the review, section 10.)

One number says how rough a cloud (or a scan) is: `prep::sheet_noise`, the median over up to 20 000
points of the standard deviation of the same-facing points within 1 mm about their own plane. It is
one number per cloud, never a local one, so a rough spot in a clean cloud is still found. It reads
0.09 mm on the laser scenes and 0.25 mm on the Full-field ones. A length that has to tell two layers
apart is `max(today's constant, 4.2 x noise)`. No fix adds a step that closes or
removes part surface: 1-3 and 7 take less away than before, 4 lets stickers be cut that stayed in the
mesh, 5 and 6 move vertices.

| Fix | Commit | What changes | Starts at |
| --- | --- | --- | --- |
| 1. Layer filter of Reconstruct | `9369194` | its two distances follow the noise; in such a cloud a dense sticker fill counts for no more points than a sheet of the scan's own density | about 0.06 mm of noise at 0.65 mm spacing, 0.04 mm at 0.4 mm |
| 2. Strays behind the surface (both tools, Make Solid per scan) | `cbbc3da`, changed in section 10 | the 0.4 mm followed the noise; now it stays, and a depth has to hold more points than the noise puts there | 0.095 mm |
| 3. Wall thickness | `e501a05` | an opposite-facing point nearer than 4.2 x noise is no other side of a wall (was 0.8 mm); in a rough cloud a wall needs at least 1 % of the places looked at | 0.19 mm |
| 4. Stickers on a rough ring | `67ef526` | the 0.25 mm limit is at least 2 x noise | 0.125 mm |
| 5. Make Solid's surface onto the data | `025a146` | scatter limit 0.1 mm or 2 x noise; support radius at least 8 x the smoothest scan's noise | 0.05 mm (limit), 0.1 mm (radius) |
| 6. Reconstruct's support radius | `a5954dd`, noise measure changed in section 10 | at least 14 x the noise of the cloud's smoother part (its 20th percentile, so a Full-field pass does not cost a laser pass its detail) | about 0.1 mm |
| 7. The foot of a boss is no sticker | `83dbd95` | a round hole in a face is not patched when a scanned wall stands on its rim, 1-6 mm high and facing outwards | every scan |

The app's **Remove Strays** (Clean stage) uses the same test as fix 2 and follows the noise with it
(`0adaba3`), so it no longer marks the inner side of a Full-field scan as strays. No app code changed.

### What each fix did

The numbers that changed, fix after fix (only rows that differ from the row above).

| Scene, mesh | After fix | signed p50 / abs p50 / p95 | no mesh % | lost % | holes mm² | invented mm² | parts, genus | failed features | probes passed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ff_plate, Reconstruct | baseline | +0.008 / 0.057 / 0.263 | 5.32 | 2.493 | 556 | 155 | 1, - | 8 | 60 |
| ff_plate, Reconstruct | 1 | +0.004 / 0.040 / 0.170 | 0.30 | 0.000 | 1 | 28 | 2, - | 8 | 69 |
| ff_plate, Reconstruct | 6 | +0.005 / 0.035 / 0.161 | 0.35 | 0.000 | 0 | 34 | 3, - | 6 | 71 |
| ff_plate, Make Solid | baseline | +0.054 / 0.065 / 0.277 | 0.06 | 0.000 | 0 | 0 | 1, 6 | 12 | 39 |
| ff_plate, Make Solid | 2 | +0.029 / 0.054 / 0.269 | 0.06 | 0.000 | 0 | 0 | 1, 7 | 8 | 60 |
| ff_plate, Make Solid | 3 | +0.028 / 0.054 / 0.269 | 0.06 | 0.000 | 0 | 0 | 1, 7 | 8 | 60 |
| ff_plate, Make Solid | 5 | +0.020 / 0.048 / 0.203 | 0.08 | 0.000 | 0 | 0 | 1, 7 | 8 | 62 |
| ff_box, Reconstruct | baseline | +0.005 / 0.039 / 0.142 | 0.06 | 0.000 | 1 | 8 | 1, - | 6 | 9 |
| ff_box, Reconstruct | 1 | +0.006 / 0.037 / 0.142 | 0.03 | 0.000 | 8 | 8 | 1, - | 6 | 13 |
| ff_box, Reconstruct | 6 | +0.009 / 0.034 / 0.126 | 0.02 | 0.000 | 2 | 5 | 1, - | 6 | 13 |
| ff_box, Make Solid | baseline | +0.050 / 0.059 / 0.175 | 0.00 | 0.000 | 0 | 0 | 1, 0 | 6 | 14 |
| ff_box, Make Solid | 2 | +0.032 / 0.049 / 0.160 | 0.01 | 0.000 | 0 | 1550 | 1, 0 | 5 | 14 |
| ff_box, Make Solid | 3 | +0.024 / 0.044 / 0.186 | 0.01 | 0.000 | 0 | 0 | 1, 0 | 5 | 15 |
| ff_box, Make Solid | 5 | +0.021 / 0.042 / 0.158 | 0.00 | 0.000 | 0 | 0 | 1, 0 | 5 | 16 |
| ff_dome, Reconstruct | baseline | +0.005 / 0.042 / 0.134 | 0.00 | 0.000 | 0 | 23 | 1, - | 10 | 68 |
| ff_dome, Reconstruct | 1 | +0.009 / 0.043 / 0.145 | 0.01 | 0.000 | 0 | 29 | 1, - | 9 | 67 |
| ff_dome, Reconstruct | 4 | +0.009 / 0.044 / 0.145 | 0.00 | 0.000 | 0 | 27 | 1, - | 8 | 75 |
| ff_dome, Reconstruct | 6 | +0.013 / 0.038 / 0.123 | 0.00 | 0.000 | 0 | 24 | 1, - | 5 | 81 |
| ff_dome, Make Solid | baseline | +0.021 / 0.050 / 0.162 | 0.08 | 0.000 | 0 | 2157 | 1, 16 | 7 | 65 |
| ff_dome, Make Solid | 2 | -0.005 / 0.052 / 0.182 | 0.23 | 0.000 | 0 | 1301 | 1, 28 | 9 | 63 |
| ff_dome, Make Solid | 3 | -0.009 / 0.048 / 0.159 | 0.00 | 0.000 | 0 | 198 | 1, 0 | 7 | 67 |
| ff_dome, Make Solid | 4 | -0.009 / 0.048 / 0.160 | 0.00 | 0.000 | 0 | 198 | 1, 0 | 6 | 73 |
| ff_dome, Make Solid | 5 | -0.003 / 0.046 / 0.150 | 0.00 | 0.000 | 0 | 204 | 1, 0 | 6 | 74 |
| ff_shell, Reconstruct | baseline | +0.009 / 0.048 / 0.164 | 0.43 | 0.065 | 9 | 50 | 1, - | 14 | 94 |
| ff_shell, Reconstruct | 1 | -0.001 / 0.047 / 0.162 | 0.29 | 0.018 | 43 | 14 | 1, - | 12 | 97 |
| ff_shell, Reconstruct | 4 | -0.001 / 0.047 / 0.161 | 0.28 | 0.018 | 4 | 14 | 1, - | 12 | 98 |
| ff_shell, Reconstruct | 6 | +0.000 / 0.043 / 0.148 | 0.30 | 0.019 | 7 | 14 | 1, - | 11 | 97 |
| ff_shell, Make Solid | baseline | +0.053 / 0.065 / 0.218 | 0.04 | 0.006 | 0 | 0 | 1, 3 | 15 | 71 |
| ff_shell, Make Solid | 2 | +0.009 / 0.048 / 0.199 | 0.06 | 0.012 | 0 | 1 | 1, 8 | 11 | 101 |
| ff_shell, Make Solid | 5 | +0.007 / 0.046 / 0.168 | 0.10 | 0.012 | 0 | 1 | 1, 8 | 13 | 98 |
| laser_plate, Reconstruct | baseline | -0.001 / 0.035 / 0.121 | 3.37 | 0.745 | 55 | 2 | 1, - | 8 | 64 |
| laser_plate, Reconstruct | 1 | -0.001 / 0.035 / 0.121 | 3.17 | 0.692 | 53 | 2 | 1, - | 8 | 63 |
| laser_plate, Make Solid | baseline | +0.005 / 0.024 / 0.129 | 0.76 | 0.234 | 0 | 3 | 3, 9 | 8 | 65 |
| laser_plate, Make Solid | 5 | +0.005 / 0.024 / 0.120 | 0.68 | 0.229 | 0 | 3 | 3, 9 | 8 | 65 |
| laser_plate, Make Solid | 7 | +0.005 / 0.024 / 0.124 | 0.18 | 0.012 | 0 | 0 | 1, 8 | 8 | 62 |
| laser_box, Reconstruct | baseline | -0.001 / 0.038 / 0.151 | 8.83 | 1.494 | 341 | 2 | 1, - | 6 | 17 |
| laser_box, Reconstruct | 1 | -0.001 / 0.038 / 0.151 | 8.82 | 1.484 | 302 | 2 | 1, - | 6 | 17 |
| laser_box, Make Solid | baseline | +0.002 / 0.033 / 0.144 | 0.01 | 0.000 | 0 | 0 | 1, 0 | 6 | 16 |
| laser_box, Make Solid | 5 | +0.003 / 0.033 / 0.143 | 0.02 | 0.000 | 0 | 0 | 1, 0 | 6 | 17 |
| laser_dome, Reconstruct | baseline | +0.009 / 0.044 / 0.138 | 0.50 | 0.000 | 0 | 0 | 1, - | 8 | 74 |
| laser_dome, Make Solid | baseline | +0.004 / 0.028 / 0.105 | 0.00 | 0.000 | 0 | 4 | 1, 0 | 2 | 91 |
| laser_dome, Make Solid | 5 | +0.004 / 0.028 / 0.106 | 0.00 | 0.000 | 0 | 4 | 1, 0 | 2 | 91 |
| laser_shell, Reconstruct | baseline | +0.001 / 0.048 / 0.165 | 1.74 | 0.098 | 112 | 13 | 1, - | 13 | 97 |
| laser_shell, Reconstruct | 1 | +0.001 / 0.048 / 0.165 | 1.71 | 0.086 | 104 | 14 | 1, - | 13 | 95 |
| laser_shell, Make Solid | baseline | +0.002 / 0.032 / 0.147 | 0.36 | 0.067 | 0 | 6 | 3, 4 | 12 | 89 |
| laser_shell, Make Solid | 5 | +0.002 / 0.032 / 0.144 | 0.34 | 0.067 | 0 | 6 | 3, 4 | 12 | 90 |
| laser_shell, Make Solid | 7 | +0.002 / 0.032 / 0.144 | 0.25 | 0.028 | 0 | 4 | 1, 4 | 12 | 90 |

### Which scans are meshed differently now

- **Full-field HD passes, and any other scan as rough** (above 0.1-0.2 mm): both tools, everywhere.
- **Laser passes**: Make Solid's surface is put onto the data in more places, and Reconstruct's layer
  filter keeps a few more points. The differences are small.
- **Any scan with screw bosses**: Make Solid no longer patches their feet.
- **Imports as smooth as Revo's** (0.025 mm): no change, but for the boss feet.

## 6. After the fixes

| Scene | Mesh | signed p50 / abs p50 / p95 | no mesh % | lost % | lost any % | inner % | invented mm² | holes mm² | data mm | tight, parts, genus | failed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| own_ff_box | Reconstruct | +0.005 / 0.039 / 0.142 → **+0.009 / 0.034 / 0.126** | 0.06 → **0.02** | 0.00 | 0.00 | 0.005 → **0.009** | 8 → **5** | 1 → **2** | 0.030 | no, 1, - | 6 |
| own_ff_box | Make Solid | +0.050 / 0.059 / 0.175 → **+0.021 / 0.042 / 0.158** | 0.00 | 0.00 | 0.00 | 0.004 → **0.002** | 0 | 0 | 0.030 | yes, 1, 0 | 6 → **5** |
| own_ff_dome | Reconstruct | +0.005 / 0.042 / 0.134 → **+0.013 / 0.038 / 0.123** | 0.00 | 0.00 | 3.19 → **3.16** | 0.000 → **0.004** | 23 → **24** | 0 | 0.029 | no, 1, - | 10 → **5** |
| own_ff_dome | Make Solid | +0.021 / 0.050 / 0.162 → **-0.003 / 0.046 / 0.150** | 0.08 → **0.00** | 0.00 | 0.00 → **2.50** | 0.000 | 2157 → **204** | 0 | 0.029 | yes, 1, 16 → **yes, 1, 0** | 7 → **6** |
| own_ff_plate | Reconstruct | +0.008 / 0.057 / 0.263 → **+0.005 / 0.035 / 0.161** | 5.32 → **0.35** | 2.49 → **0.00** | 3.60 → **1.14** | 0.017 → **0.000** | 155 → **34** | 556 → **0** | 0.032 | no, 1, - → **no, 3, -** | 8 → **6** |
| own_ff_plate | Make Solid | +0.054 / 0.065 / 0.277 → **+0.020 / 0.048 / 0.203** | 0.06 → **0.08** | 0.00 | 1.14 | 0.000 → **0.003** | 0 | 0 | 0.032 | yes, 1, 6 → **yes, 1, 7** | 12 → **8** |
| own_ff_shell | Reconstruct | +0.009 / 0.048 / 0.164 → **+0.000 / 0.043 / 0.148** | 0.43 → **0.30** | 0.07 → **0.02** | 0.10 → **0.05** | 0.003 → **0.001** | 50 → **14** | 9 → **7** | 0.035 | no, 1, - | 14 → **11** |
| own_ff_shell | Make Solid | +0.053 / 0.065 / 0.218 → **+0.007 / 0.046 / 0.168** | 0.04 → **0.10** | 0.01 | 0.02 → **0.03** | 0.000 → **0.003** | 0 → **1** | 0 | 0.035 | yes, 1, 3 → **yes, 1, 8** | 15 → **13** |
| own_laser_box | Reconstruct | -0.001 / 0.038 / 0.151 | 8.83 → **8.82** | 1.49 → **1.48** | 2.11 → **2.10** | 0.000 | 2 | 341 → **302** | 0.024 | no, 1, - | 6 |
| own_laser_box | Make Solid | +0.002 / 0.033 / 0.144 → **+0.003 / 0.033 / 0.143** | 0.01 → **0.02** | 0.00 | 0.00 | 0.002 → **0.000** | 0 | 0 | 0.024 | yes, 1, 0 | 6 |
| own_laser_dome | Reconstruct | +0.009 / 0.044 / 0.138 | 0.50 | 0.00 | 2.34 | 0.000 | 0 | 0 | 0.026 | no, 1, - | 8 |
| own_laser_dome | Make Solid | +0.004 / 0.028 / 0.105 → **+0.004 / 0.028 / 0.106** | 0.00 | 0.00 | 0.14 | 0.000 | 4 | 0 | 0.026 | yes, 1, 0 | 2 |
| own_laser_plate | Reconstruct | -0.001 / 0.035 / 0.121 | 3.37 → **3.17** | 0.74 → **0.69** | 2.99 → **2.91** | 0.005 → **0.004** | 2 | 55 → **53** | 0.020 | no, 1, - | 8 |
| own_laser_plate | Make Solid | +0.005 / 0.024 / 0.129 → **+0.005 / 0.024 / 0.124** | 0.76 → **0.18** | 0.23 → **0.01** | 1.46 → **1.18** | 0.028 → **0.005** | 3 → **0** | 0 | 0.020 | yes, 3, 9 → **yes, 1, 8** | 8 |
| own_laser_shell | Reconstruct | +0.001 / 0.048 / 0.165 | 1.74 → **1.71** | 0.10 → **0.09** | 0.29 → **0.28** | 0.005 | 13 → **14** | 112 → **104** | 0.027 | no, 1, - | 13 |
| own_laser_shell | Make Solid | +0.002 / 0.032 / 0.147 → **+0.002 / 0.032 / 0.144** | 0.36 → **0.25** | 0.07 → **0.03** | 0.22 → **0.11** | 0.020 → **0.003** | 6 → **4** | 0 | 0.027 | yes, 3, 4 → **yes, 1, 4** | 12 |

Against the targets of the task:

| Target | Result |
| --- | --- |
| `outer_abs_p50_mm` ≤ 0.05 laser, ≤ 0.10 Full-field | met everywhere: laser 0.024-0.048 mm, Full-field 0.034-0.048 mm |
| signed median not moved away from 0 by more than 0.01 mm | met; the largest move away is 0.007 mm (`own_ff_dome`, Reconstruct), the Full-field solids came in from +0.05 to +0.02 mm or less |
| `outer_abs_p95_mm` not worse | met: Full-field 0.011-0.102 mm better; laser between 0.006 mm better and 0.002 mm worse (the laser dome, below the comparison's 0.005 mm tolerance) |
| `lost_share` ≤ 1 % | met in 15 of 16 meshes. **Missed: `own_laser_box`, Reconstruct, 1.48 %** (`data_abs_p50_mm` 0.024 mm); the points are gone after Merge, see "Open" |
| `inner_layer_share` ≤ 0.1 % | met (at most 0.009 %) |
| Make Solid watertight, 1 component | met everywhere (two laser scenes had 3) |
| no more failed features than before | met: 19 features pass that failed before; one sticker site (`O4`, `own_ff_shell`, Reconstruct) fails that passed |

What got worse, or did not improve:

- **Tunnels.** The Make Solid genus of `own_ff_shell` goes from 3 to 8 (true: 2) and of `own_ff_plate`
  from 6 to 7 (true: 5). It comes with fix 2, which keeps the points on the inner side of the noise. The
  tunnel detector finds the extra ones in the thin ribs (1.2 mm: about five times the noise): small holes
  through the rib. "Close tunnels" (off by default) closes none of them; it tried 120 cuts on each part and
  refused all, most often because the surface there is measured. On `own_laser_plate` the genus goes from
  9 to 8.
- **Loose scraps.** Reconstruct leaves two scraps of about 300 triangles 1 mm beside `own_ff_plate`'s side faces (3 pieces, was 1); surface that
  does not exist near the data still falls from 155 to 34 mm².
- **Screw recesses in the bosses** are filled a little deeper on `own_laser_plate` now that the bosses are
  attached: 3 more probes in the recesses fail in Make Solid (62 of 75 pass, 65 before). Capped pilots
  are the known fault; they are counted in the numbers above.
- **The dome's rim.** Make Solid of `own_ff_dome` no longer covers 2.5 % of the surface at the edge of the scan
  (`lost any`, places with fewer than three points near; 0 before, when the false sheet covered them; Reconstruct
  leaves out 3.2 % there before and after). Nothing properly scanned is lost (`lost` 0.00 %).
- **Not improved:** the laser scenes' failed feature checks in Reconstruct (6, 8, 8, 13) are the same as before.

## 7. Nothing else moved

1. **Old scenes are the same data.** Every `.ply`, `.labels`, `.mkf` and `truth.json` of the old scenes
   has the same SHA-256 generated by `dev` and by this branch.
2. **The results are stable.** Two runs of `dev` gave the same SHA-256 for all 86 meshes (84 of the old
   scenes, 2 of the real shell).
3. **Stage A changed no old number.** `compare.py --common` of `dev` and Stage A: 5019 numbers compared,
   none differs, and all 86 meshes are identical.
4. **Clean clouds.** 79 of the 84 old-scene meshes are byte-identical after the fixes. The five others are
   all Make Solid's:

   | Scene | Why | Before | After |
   | --- | --- | --- | --- |
   | `shell_two_pass` | bosses (fix 7) | 3 bodies, 0.060 % lost, 4.6 mm² invented | 1 body, 0.015 %, 0 mm² |
   | `shell_three_pass` | bosses | 3 bodies, 0.062 %, 3.5 mm² | 1 body, 0.024 %, 0 mm² |
   | `align_rim_trimmed` | bosses | 3 bodies, 0.071 %, 4.5 mm² | 1 body, 0.023 %, 0 mm² |
   | `plate_screws_bosses_ribs` | bosses | 1 body, 0.095 %, 1.0 mm², 69 probes | 1 body, 0.000 %, 0 mm², 70 probes |
   | `dome_r60_noise_010` | 0.08 mm of noise measured: the projection's limit is 0.16 mm | 90 probes, p95 0.0907 mm | the same to 0.0001 mm |

   `compare.py --worse --common` lists no number of an existing scene, and names the relief, stray and
   hole groups as clean (`relief_fine`, `shell_two_pass`, `shell_three_pass`, `shell_on_rim`,
   `flat_laser_strays`, `flat_vents`, `flat_vents_same_side`, `perforated_grille`,
   `perforated_grille_same_side`, `heldout_faces_a`, `heldout_faces_b`, `plate_screws_bosses_ribs`).
   All 31 numbers it does list are of `own_*` scenes; those that matter are in section 6.
5. **Real shell** (`revo-shell-v1`): both meshes of the app run are **byte-identical** to before (same SHA-256).
   Make Solid: genus 10, 1 component, watertight, wall 3.018 mm (median).

## 8. Tests

New tests, and how each was shown to be able to fail:

| Test | Evidence |
| --- | --- |
| Metrics on hand-made meshes (`own_scan_tests.rs`): moved out by 0.07 mm, a 5 mm hole in a face, a second sheet 0.6 mm inside, a 0.9 mm plate without its top, an open rim over a rib, a sheet over nothing with data 0.1 mm off | every metric's rule broken by hand once: the matching test failed |
| Capture scenes: patch spread, repeatable passes, counts and settings kept on disk, no `capture` key in old scenes, the settings pinned to the app's source | without frame error and view-locked part the spread falls to 0.066 / 0.008 mm |
| `a_thin_full_field_plate_keeps_both_faces` (2 mm plate, end to end) | on the old mesher: "reconstruct: 0.03226 of the scanned surface lost", 9 pieces |
| `a_small_laser_part_…`, `a_small_full_field_part_…` (30 x 30 x 5 mm, screw hole, sticker) | pass on the old mesher too: they guard the limits, the rules have the tests below |
| `a_laser_pass_and_a_full_field_pass_make_one_surface` | not shown to fail on the old mesher; checks the mixed pair: with the Full-field pass laid 0.15 mm too deep the surface stays within 0.03 mm of the laser's where both scans saw it |
| Mesh crate (`solid/tests_noise.rs`, `implicit_tests.rs`): layer filter, stray distance (also Remove Strays), wall thickness, sticker limit, projection, support radius | each asserts that the old fixed length shows the fault, that the new one keeps the sheet (mean shift below 0.01 mm), and that a 0.025 mm cloud is treated exactly as before |
| `the_foot_of_a_boss_is_no_marker_and_the_boss_stays_on_its_plate` | fails with the rule taken out |
| `tools/eval/test_compare.py` | `--worse` and `--common`, with an unknown key and a changed `isolation.lowest` |


Existing tests, on the branch's code at `5a8118c` (no limit of an existing test changed):

| Suite | Result |
| --- | --- |
| `scancraft-mesh` | 177 passed, 0 failed, 3 ignored |
| `scancraft-synth` | 52 passed, 0 failed, 2 ignored |
| `scancraft` (app, code unchanged) | 692 passed, 4 failed, 29 ignored, 2 discovery tests left out (no network). The 4 are simulator tests that failed on a busy machine: two ran out of time and pass alone, two are flaky on `dev` too (section 9) |
| `synth_catalogue` (ignored by default) | every scene within its limits, the eight new ones included, but for `relief_fine`, which fails the same way on `dev` |
| `tools/eval/test_compare.py` | passed |
| Real shell, end to end (`tools/eval/run.sh --real`) | passed, same bytes as before |

The suites ran without link-time optimisation to save time; the evaluation used the normal release build.

## 9. Open

- **Merge drops true surface on sparsely seen faces** (`crates/scancraft-align/src/merge.rs`, the
  statistical outlier filter: 12 neighbours, 3 standard deviations). It compares every point's distance to its
  neighbours with one mean for the whole cloud. A side wall seen at a steep angle has half the
  density of the top, so its points count as outliers: on `own_laser_box` 1587 points go (3.2 %), 1561
  of them on the true surface. Without the filter Reconstruct loses 0.006 % instead of 1.48 % and
  has 59 mm² of holes instead of 302; `own_laser_plate` goes from 0.69 % to 0.13 %. Not changed here (another crate, off limits). Suggested: judge a
  point by the density round its neighbours instead of by the whole cloud's, or keep points that lie on
  a sheet of their neighbours whatever their spacing.
- **Small holes through 1.2 mm ribs in Full-field solids** (`own_ff_shell` genus 8, was 3, true 2;
  `own_ff_plate` 7, was 6, true 5). Before, the inner points that cause them were thrown away with real
  surface. "Close tunnels" does not close them. A cure has to tell the two faces of a thin wall apart by their
  normals where the solid is solved.
- **Two loose scraps** of about 300 triangles beside `own_ff_plate` in Reconstruct, 1 mm off its side faces.
- **One sticker site** (`O4` on `own_ff_shell`, Reconstruct) fails that passed before.
- **Scan offsets that are not there**: `own_laser_box`'s second pass is still shifted by 0.014 mm.
- **Two app tests are flaky, on `dev` too**: `locating_is_judged_on_the_settings_the_capture_runs_with` and
  `a_continue_is_refused_with_a_reason_when_the_scanner_or_the_mode_cannot_take_it` lose the simulated pass
  now and then (6 of 40 runs on `dev`, 4 of 40 here, run in turn).
- **`synth_catalogue` fails on `dev` already** (`relief_fine`, Reconstruct: 6 failed features, limit 5) and still does.
- **Simulation only.** The scenes have zero-mean errors and no pass errors. Full-field at High Detail
  (0.3 mm) and laser together with Full-field are only touched by a test. The laser class's 0.10 mm is the task's
  assumption, no measurement. The check on the owner's own recordings is still to be done locally.

### Lines for open-issues / STATUS

> - Merge's outlier filter drops the points of sparsely scanned faces (synthetic High Detail laser box:
>   1.5 % of the surface lost in Reconstruct, 0.006 % without the filter). Report
>   `2026-12-22-mesh-own-scan-noise.md` §9.
> - Make Solid at Full-field noise: small holes through 1.2 mm thin ribs, which "Close tunnels" does not close.
> - Meshing at our own scan noise (0.10 mm laser, 0.23 mm Full-field): fixed on eight synthetic scenes;
>   check on real recordings open.

## 10. Review

An independent review found eight points. All eight were checked; the high and the four medium ones
were real and are fixed (finding 2 not completely), each with a test that fails on the reviewed commit (`b725b4b`) or with the fix
switched off. "Before" below is that commit.

| Finding | Result |
| --- | --- |
| 1. Relief all over a part is measured as noise and smoothed away | fixed |
| 2. Strays 0.4-1.0 mm behind a rough surface stay and pull it inwards | mostly fixed, in Make Solid, Remove Strays and Reconstruct (same fault there); strays closer than about 3 x the noise are still only partly found |
| 3. Two clean passes beside each other are measured as noise | fixed with 1 |
| 4. `compare.py --common` hides a mesh that was not built | fixed: one row, "not built", worse with `--worse` |
| 5. No mesh test guards the support radius | test added |
| 6. A sticker beside a step is patched across it at Full-field noise | not changed: the price of patching stickers in rough scans at all (fix 4) |
| 7. Some copied app settings are not pinned | the default numbers, Merge's call, the scan priority and the anchor are pinned now |
| 8. 42 existing scenes, not 43 | corrected |

### Noise is no longer relief or a second pass (1, 3)

The noise was the scatter of the points about a plane within 1 mm. Studs, a knurl or a second pass
0.5 mm lower scatter too. Two more measures are taken at the same places: how far the 12 nearest
neighbours lie off a point along their own normals (lower quartile, so half of them may be of another
pass), and the scatter about a curved surface. Where one of them reads below 0.9 of the plane's
(median over the places), the noise is scaled down to it. Plain captured scans read 0.92-1.26, so
their noise is what it was; a knurl reads at most 0.87, studs and doubled passes 0.13-0.88.

Reconstruct with the app's chain (Merge 0.3 mm, cell 0.35 mm, 2 steps), round studs with flanks 0.12 of
their pitch wide, and a knurl captured with this report's laser model:

| Part | Cloud noise | Support radius | Height in the mesh | Error p95 |
| --- | --- | --- | --- | --- |
| studs 0.8 mm every 2.5 mm | 0.09 mm | 1.98 -> 1.26 mm | 0.756 -> 0.844 mm | 0.271 -> 0.089 mm |
| studs 0.6 mm every 2 mm | 0.025 mm | 2.00 -> 1.40 mm | 0.202 -> 0.673 mm | 0.430 -> 0.162 mm |
| studs 0.6 mm every 2 mm | 0.09 mm | 2.46 -> 1.42 mm | 0.049 -> 0.656 mm | 0.482 -> 0.207 mm |
| knurl 1 mm every 3 mm | laser, High Detail | 1.77 -> 1.39 mm | 0.838 -> 0.925 mm | 0.177 -> 0.179 mm |
| knurl 0.8 mm every 2.5 mm | laser, High Detail | 1.82 -> 1.47 mm | 0.548 -> 0.705 mm | 0.198 -> 0.172 mm |
| knurl 0.6 mm every 2 mm | laser, High Detail | 1.75 -> 1.48 mm | 0.349 -> 0.452 mm | 0.203 -> 0.183 mm |

These studs were scanned with true normals and gentler flanks than the reviewer's, so the numbers are
not the review's; the fault is the same. A 1 mm knurl in a **Full-field** scan stays badly meshed (support radius 3.4 mm,
before and after): there every measure reads it as noise.

Two clean passes on top of each other, a groove 0.5 mm deep and 1 mm wide:

| Detail, gap between the passes | Support radius | Groove depth |
| --- | --- | --- |
| Standard, 0.4 mm | 2.12 -> 1.77 mm | 0.377 -> 0.420 mm |
| Standard, 0.5 mm | 3.55 -> 1.64 mm | lost -> 0.448 mm |
| Standard, 0.7 mm | 4.34 -> 1.75 mm | lost -> 0.589 mm |
| High Detail, 0.3 mm | 2.09 -> 0.99 mm | 0.382 -> 0.598 mm |

"Lost": no mesh was left at the groove. Depths over 0.5 mm are the raggedness of the doubled surface, as on `dev`.

### Strays behind a rough surface (2)

The stray test's 0.4 mm no longer grows with the noise. In a scan where the noise reaches that far, a
point also has to have company: within one standard deviation of its depth there must be at least twice as
many points, and eight more, than the surface's own noise puts there. A point that faces away from the
surface in front is the other face of a thin wall and stays.

A 40 x 40 mm face with 952 strays in lines 2 mm wide (`behind_strays`, which Remove Strays uses):

| Noise, depth | Strays marked: `dev` / before / now | True points marked (of 6400): `dev` / before / now |
| --- | --- | --- |
| 0.10 mm, 0.5 mm | 665 / 249 / 648 | 5 / 0 / 0 |
| 0.10 mm, 0.8 mm | 952 / 952 / 931 | 5 / 0 / 0 |
| 0.23 mm, 0.5 mm | 165 / 0 / 52 | 218 / 1 / 1 |
| 0.23 mm, 0.8 mm | 655 / 2 / 620 | 293 / 1 / 5 |
| 0.23 mm, 1.2 mm | 753 / 222 / 737 | 260 / 1 / 0 |

The same face on a 3 mm plate at 0.23 mm noise. Share of the surface right above the stray lines that lies
more than 0.3 mm too low:

| Tool, depth | `dev` | Before | Now |
| --- | --- | --- | --- |
| Make Solid, 0.65 mm | 0.0 % | 16.8 % | 9.2 % |
| Make Solid, 0.8 mm | 0.0 % | 3.3 % | 0.7 % |
| Reconstruct, 0.65 mm | 32.9 % | 23.0 % | 3.1 % |
| Reconstruct, 0.8 mm | 4.9 % | 16.2 % | 4.2 % |
| Reconstruct, 1.2 mm | 0.0 % | 2.8 % | 2.8 % |

(For Reconstruct, `dev` is this branch with `dev`'s fixed layer distances.) Reconstruct runs the stray test
only in clouds rougher than 0.095 mm.

**Still open:** strays closer than about three times the noise. At 0.65 mm `dev` has no dents because it also takes
240 true points from the inner side of the surface, which is the fault fix 2 cured (surface 0.03 mm too far out);
of the strays themselves it leaves almost as many (499, now 557). A rule that found more of
them took up to four times as many true points of the `own_ff_*` scans, so it was not kept.
Reconstruct at 1.2 mm is worse than `dev`.

### Measured again

Full evaluation (`tools/eval/run.sh --full --real`) on `d6a48d4`, against the reviewed commit's:

- **All 42 old scenes and the four laser scenes:** both meshes of each byte-identical to the reviewed commit's, so sections
  6 and 7 hold for them unchanged.
- **The four Full-field scenes** (the only meshes that changed; what is not listed is equal at the shown digits):

  | Scene | Mesh | signed p50 / abs p50 / p95 | no mesh % | invented mm² | failed |
  | --- | --- | --- | --- | --- | --- |
  | own_ff_box | Reconstruct | +0.009 / 0.034 / 0.126 -> 0.127 | 0.02 | 5 | 6 |
  | own_ff_box | Make Solid | +0.021 / 0.042 / 0.158 -> 0.159 | 0.00 | 0 | 5 |
  | own_ff_dome | both | the same | | | |
  | own_ff_plate | Reconstruct | +0.005 -> +0.006 / 0.035 / 0.161 | 0.35 -> 0.31 | 34 -> 32 | 6 -> 5 |
  | own_ff_plate | Make Solid | +0.020 / 0.048 / 0.203 -> 0.200 | 0.08 | 0 | 8 |
  | own_ff_shell | Reconstruct | +0.000 -> +0.001 / 0.043 / 0.148 | 0.30 -> 0.27 | 14 -> 13 | 11 |
  | own_ff_shell | Make Solid | +0.007 / 0.046 -> 0.047 / 0.168 -> 0.167 | 0.10 -> 0.09 | 1 | 13 |

  Lost surface, holes, parts and genus did not change.
- **Slightly worse in them** (`compare.py --worse`): three probes that passed fail now (one each in `own_ff_box`
  Reconstruct, 12 instead of 13, `own_ff_shell` Reconstruct, 96 instead of 97, and `own_ff_shell` Make Solid, 97 instead of 98),
  0.3 mm² more invented surface in that solid, and the 99th percentile of `own_ff_box` Reconstruct is 0.556 mm instead of 0.542. 0 of 5019 numbers of the old scenes are worse than on `dev`.
- **Real shell:** both meshes byte-identical to `dev`'s (genus 10, 1 component, watertight, wall 3.018 mm).

Tests on the same commit:

| Suite | Result |
| --- | --- |
| `scancraft-mesh` | 184 passed, 0 failed, 3 ignored (7 new) |
| `scancraft-synth` | 53 passed, 0 failed, 2 ignored (1 new) |
| `tools/eval/test_compare.py` | 11 passed (2 new) |
| `scancraft` (app), without the discovery tests | 695 passed, 1 failed, 29 ignored: `locating_is_judged_on_the_settings_the_capture_runs_with`, flaky on `dev` too (section 9); alone it passed 2 of 3 runs |
| `synth_catalogue` | 38 of 39 scenes within their limits; `relief_fine` is over by one feature (Reconstruct, 6 of at most 5), as on `dev` |

| New test | Fails on |
| --- | --- |
| `relief_all_over_and_a_doubled_sheet_are_not_noise`, `relief_all_over_and_doubled_passes_do_not_widen_the_radius` | the reviewed commit (studs read 0.209 mm of noise in a 0.025 mm cloud) |
| `a_knurl_all_over_a_part_is_not_smoothed_away` (captured scene, end to end) | the reviewed commit (0.796 mm of 1 mm) |
| `strays_behind_a_rough_surface_go_and_the_surface_stays` | the reviewed commit (284 of 952 strays found) |
| `strays_behind_a_rough_face_leave_no_dents_in_the_solid` | the reviewed commit (3.1 % of the top above the strays too low, now 0.5 %) |
| `strays_close_behind_a_rough_surface_are_not_meshed` | Reconstruct without its stray test (15.4 % too low, now 3.5 %) |
| `the_faces_of_a_rough_thin_plate_are_no_strays_behind_each_other` | the reviewed commit (1003 of 12 800 points marked, now 33) and the new stray test without its rule for the far face (619) |
| `a_rough_cloud_is_averaged_over_a_wider_radius` | fix 6 switched off (0.180 mm rms, 0.062 with it) |
| `a_mesh_that_was_not_built_is_worse_whatever_the_options` | the old `compare.py` |
| the pinned settings | `solid_cell_mm` 0.6 or `merge_sigma` 5 in the app's source (the reviewer's two edits) |

A bug this found on the way: two worktrees sharing one `CARGO_TARGET_DIR` can run the other one's build. The "before"
numbers here come from a target folder of their own.
