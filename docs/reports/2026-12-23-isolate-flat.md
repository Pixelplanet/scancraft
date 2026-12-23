# Find the part by itself: flat parts and turntables, 2026-12-23

Branch `agent/j-20261222-212529-1b5a`, base `46057e8` (`dev`). Job `isolate-flat`.

**State: in progress.** This version holds the baseline and the fixed measures.

## 1. The measures, fixed before the work

| # | Measure | Limit |
| --- | --- | --- |
| 1 | Part-only catalogue passes, S1, R3 fused | no fewer points than the base; no more notes than the base (1) |
| 2 | R2 | at least 22 828 points, all of the part |
| 3 | Every raw catalogue pass with a table: part points kept | at least 99 % |
| 4 | Same passes: lost surface | no patch of 20 or more points |
| 5 | `perforated_grille` 1 | at least 99 % of the part (today 61 %) |
| 6 | Same passes unless kept whole: table and clutter kept | at most 2 % (`perforated_grille` 5 %: 1.2 m of contact line), no clutter piece |
| 7 | Raw catalogue passes with a table kept whole | at most 2, each with a note, not `heldout_faces_a` 1 or `flat_plate_bare_table`; passes with any note: at most 6 |
| 8 | S2, S3 | per scan at most 200 points of today's object dropped, 1 000 added (Plane Cut today: 7 / 847 and 181 / 12) |
| 9 | R1, R3 | at least 99.5 % of the reference part points kept; total within 3 % of today's; the raised-plate note shows |
| 10 | R1 and R3 with one exclude click on the disc | at least 99 % of the reference part points kept, at most 1 % outside the part's box, total within 5 % of the hand cuts (section 2) |
| 11 | Held-out seeds 101-130, one run | 3 and 4 hold in every pass, noted or not (at most 1 exception, explained); 6 for desk and clutter (at most 3 exceptions); at most 3 kept whole although a table is there; at most 4 notes without a raised plate |
| 12 | `synth_plane_cut`, After columns | identical to the base |
| 13 | Make Solid without `--truth-isolation` | pieces and genus not further from the truth than the base in any scene; `flat_vents` and `box_edges` equal to the truth |
| 14 | `real_data`, `real_data_trim`, Make Solid on S1-S3 | pass with unchanged limits; genus not higher |
| 15 | Time on S2 (683 528 points) | at most 1 s more than the base |

(The hand cuts: Plane Cut leaves 22 083 points on R1 and 48 754 on R3.)

## 2. The baseline

Measured with `crates/scancraft-synth/examples/isolate_truth` on the base library: the 36 raw
catalogue passes with a table, 53 passes holding only the part (17 catalogue passes without a table
and the part of the 36 alone), the shell scans S1-S3 and the ice scraper R1-R3.

| | Base |
| --- | --- |
| Part kept below 99 % | 7 passes: `perforated_grille` 1 60.8 %, six dome passes 95.7-96.1 % |
| Lost patch of 20 or more points | the same 7 (8 945 points on the grille, 23-45 on the domes) |
| Table or clutter over the limit | 22 passes (5-26 % of the table and clutter points kept, up to 3 blocks or cans) |
| Kept whole although there is a table | 5, none with a note: `flat_markers`, `heldout_faces_a` 1, `flat_laser_strays`, `flat_plate_bare_table`, `cut_join_shell` |
| Part-only passes that lose points | 2, one point each (`dome_r60_noise_010`, `dome_bare_table`) |
| Part-only passes with a note | 1 (`perforated_grille` 1) |
| S1 / S2 / S3 kept | 292 742 (whole) / 184 632 / 335 321 |
| R1 / R2 / R3 kept | 49 091 / 22 828 / 89 504 (R1 and R3 with the disc, no note) |
| R2 fused / R3 fused | 162 337 / 109 827 (whole) |

These agree with the numbers the job started from.
