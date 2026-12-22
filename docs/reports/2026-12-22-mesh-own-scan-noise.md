# Meshes at ScanCraft's own scan noise (2026-12-22)

Branch `agent/j-20261222-090129-4046`, base `dev` at `75af5a9`.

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
