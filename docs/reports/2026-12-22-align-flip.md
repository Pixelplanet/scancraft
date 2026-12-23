# Why Align turned one ice scraper scan by 180° (2026-12-22)

Branch `agent/j-20261222-122929-7011`. Base for every "before" number: `da421f5`. Test set:
`revo-scraper-v1` (R1-R3). Scope: `crates/scancraft-align`, its tests, one example and one test in
`crates/scancraft-synth`. No scanner and no window was used.

## 1. Answer

- **The cause.** The scraper was turned over between R1 and R2, so the two scans share only its rim.
  Align never tried that placement. It folded R2's back onto R1's front instead: 179.0° / 25.3 mm
  off, verdict Good, confirmed from both directions, not flagged.
- **Why the third scan suffered.** R3 stands on its edge and sees both faces, so it fits R1 and R2
  well. In Align All the folded R1-R2 placement was the better verdict, so the loop check threw out
  the *correct* R1-R3 placement. That is the picture the user saw: two scans align, the third is turned.
- **The fix.** Align now also starts from "the part was turned over", refines such a rim contact
  properly, lets the part rest on the other scan's table, and uses the outer outline to decide between
  placements that fit about equally well. R2 → R1 is now 0.27° / 0.15 mm off.
- **A second cause.** With the turntable left on the scans, R3 → R1 matched turntable to turntable and
  was settled at 91.6°. Such a placement is now Poor. It is still not *right*: that needs the
  turntable cut away first (section 6).

![Before: R2 (blue) folded into R1 (grey)](2026-12-22-align-flip-before.png)
![Now: R2's back lies one thickness below R1's front](2026-12-22-align-flip-now.png)

*R2 on R1 from the side, cleaned to the part. Top: base. Bottom: now.*

## 2. What each scan sees, and the reference poses

R1: face up (screw head, slider). R2: turned over (back, post). R3: on its edge, both faces.

The markers sit on the turntable and the blocks, none on the part. They match well, but they give the
turntable's pose, not the part's:

| Pair | Markers matched (next best) | RMS | The part moved against the markers by |
| --- | --- | --- | --- |
| R2 → R1 | 53 (5) | 0.056 mm | 179.6° / 27.1 mm |
| R3 → R1 | 53 (5) | 0.211 mm | 91.4° / 30.1 mm |
| R3 → R2 | 51 (5) | 0.166 mm | 92.0° / 30.5 mm |

So the reference poses come from the shared faces, with an ICP from a rough pose checked by eye:

| Pair | Method | Shared surface | RMS |
| --- | --- | --- | --- |
| R1 → R3 | ICP on the front | 0.785 of R1 | 0.110 mm |
| R2 → R3 | ICP on the back | 0.829 of R2 | 0.080 mm |
| R2 → R1 | both of the above combined | 0.105 (the rim) | 0.250 mm |

Six starts 2° / 1.5 mm off come back to within 0.002° / 0.001 mm. Screw head, slider, post and dimples
coincide in the rendered views. The table confirms R2 → R1 independently: at that pose R2's back lies
on R1's turntable plane to within 0.2 mm.

## 3. Hypotheses

| | Hypothesis | Result |
| --- | --- | --- |
| H1 | Fold onto the wrong face | **Confirmed.** Right pose: overlap 0.105, score 0.0336. Fold: overlap 0.617, score 0.0173 |
| H2 | Half turn in the plane | Not on the scraper. Confirmed on the notched bar (section 5) |
| H3 | Right pose never proposed | **Confirmed.** It scores twice as high as the fold, but the nearest candidate was 4.3° off and Poor. The gate for alternatives was open |
| H4 | Isolation leaves the turntable | **Confirmed, a separate failure.** `auto` and `cut` leave 27 000 (R1) and 40 000 (R3) turntable points; R3 → R1 is then settled at 91.6° |
| H5 | Lost table plane | **Rejected.** Four wrong pairs, each with and without the plane on either side: same result every time |
| H6 | Align All drops the right edge | **Confirmed, as a consequence of H1.** R1-R3 was right alone and rejected by the loop check |
| H7 | Wall search picks a wrong placement | **Rejected.** The same four pairs give the same result with `thin_wall: None` |

What each cleaning leaves (`not the part` is turntable and clutter):

| Cleaning | R1 points: of the part / not the part | R2 | R3 | Table plane |
| --- | --- | --- | --- | --- |
| `auto` (Import Scan) | 100 % / 26 937 | 100 % / 0 | 100 % / 40 549 | R1, R3 |
| `cut` (Plane Cut, Isolate Object) | 100 % / 27 183 | **32 %** / 123 | 100 % / 40 727 | all |
| `cut+sor` | 100 % / 26 853 | **32 %** / 78 | 100 % / 40 250 | all |
| `part` (second cut on the turntable) | 100 % / 0 | 100 % / 0 | 100 % / 0 | R1, R3 |
| `part+sor` | 99.8 % / 0 | 100 % / 0 | 99.2 % / 0 | R1, R3 |
| `auto` on `R2_fused`, `R3_fused` | - | 100 % / **98 843** | 98.7 % / 6 | `R2_fused` |

![R3 on R1 with the turntable left on, base](2026-12-22-align-flip-turntable.png)

*`auto`, base: R3 (blue) on R1 (grey). The turntables match, the part does not: 91.6°, settled.*

## 4. What changed

| Where | What |
| --- | --- |
| `symmetry.rs` `turned_over` | Starts for a part turned over: outlines on each other in up to 4 in-plane angles; the height from a table plane, else where most side wall meets. None for parts thinner than 3 mm |
| `symmetry.rs` `settle_band` | Refines those starts without the pairs on the edge of a scan. With them the result depended on the search radius (0.55° to 1.45°). A start that brings less than 2 % of the pass into contact is dropped first |
| `symmetry.rs` `rested` | Takes tilt and height from the other scan's table. The rim alone holds the tilt only to 1-2°. Used only when the scans fit there at least 0.9 times as well |
| `global.rs` `robust_impl` | An alternative whose fit is Poor from the source's side is dropped before the reverse and the fine comparison (not the turned-over starts when a pass has a table: resting on it can still improve them). A dense solid part took a quarter longer without this |
| `outline.rs` `silhouette_match` | Unshared area and coverage of the two outer outlines, as specified in the brief |
| `global.rs` `finish` | A rival whose outline agrees clearly better replaces the best result (ratio from 0.7) or makes it ambiguous (0.3 to 0.7). A rival with a clearly worse outline no longer counts as ambiguity, if the best result agrees in fine detail. The opening check goes first |
| `quality.rs` `estimated_conflict` | For passes without views: the share of surface one scan puts above what the other one shows there, seen from the side its surfaces face. From 0.06 on it is the visibility conflict of `align_robust`'s results; less counts as none. Not used when the two scans were taken from different sides, or for a placement through a wall |

No fields were added to `Candidate`, `Quality` or `RobustAlignment`, and no `Symmetry` variant. The
gate (C), `graph.rs` (D) and `isolation.rs` (E) are unchanged: nothing showed a need. Of B, I left out
the extra turns about the footprint's centre for the same reason: the missing start was the turned-over
one.
`estimated_conflict` is not in the brief's list. I added it because "never settled when wrong" fails
without it for the scans with the turntable left on.

## 5. Results

### Scraper, before and after

"Right" is within 1° and 1.5 mm RMS of the reference; "settled" is what the app shows as Good.
`part` is a cleaning I added: a second Plane Cut on the turntable's top, which is what a user does who
sees the turntable still there. `+sor` is Remove Outliers 12 / 3.

| Run | Base | Now |
| --- | --- | --- |
| auto R2 to R1 | 179.74° / 25.28 mm, Good, ambiguous 0.71, not offered, 6.1 s, wrong | 179.35° / 101.72 mm, Uncertain, no flag, not offered, 5.7 s, wrong |
| auto R3 to R1 | 91.56° / 30.39 mm, Good, no flag, not offered, 8.5 s, **wrong, settled** | 91.58° / 30.52 mm, Poor, no flag, not offered, 7.5 s, wrong |
| auto R3 to R2 | 103.11° / 63.28 mm, Uncertain, ambiguous 0.86, not offered, 11.7 s, wrong | 132.22° / 69.64 mm, Good, ambiguous 0.72, not offered, 7.2 s, wrong |
| cut R2 to R1 | 175.20° / 60.51 mm, Uncertain, no flag, not offered, 3.1 s, wrong | 175.20° / 60.51 mm, Uncertain, no flag, not offered, 3.0 s, wrong |
| cut R3 to R1 | 91.64° / 30.54 mm, Good, no flag, not offered, 8.1 s, **wrong, settled** | 91.69° / 30.74 mm, Poor, no flag, not offered, 7.1 s, wrong |
| cut R3 to R2 | 172.92° / 109.08 mm, Poor, no flag, not offered, 4.4 s, wrong | 172.92° / 109.08 mm, Poor, no flag, not offered, 4.2 s, wrong |
| cut+sor R2 to R1 | 179.51° / 79.29 mm, Good, ambiguous 1.00, not offered, 3.1 s, wrong | 179.51° / 79.29 mm, Good, ambiguous 1.00, not offered, 2.8 s, wrong |
| cut+sor R3 to R1 | 91.49° / 30.31 mm, Good, no flag, not offered, 54.4 s, wrong | 174.68° / 100.71 mm, Poor, no flag, not offered, 55.1 s, wrong |
| cut+sor R3 to R2 | 106.40° / 48.97 mm, Poor, no flag, not offered, 5.5 s, wrong | 106.40° / 48.97 mm, Poor, no flag, not offered, 5.4 s, wrong |
| part R2 to R1 | 178.99° / 25.27 mm, Good, no flag, not offered, 1.9 s, **wrong, settled** | 0.27° / 0.15 mm, Uncertain, no flag, offered, 2.6 s, **right** |
| part R3 to R1 | 0.05° / 0.04 mm, Good, no flag, offered, 2.4 s, **right** | 0.05° / 0.04 mm, Good, no flag, offered, 2.1 s, **right** |
| part R3 to R2 | 0.03° / 0.01 mm, Good, no flag, offered, 2.5 s, **right** | 0.03° / 0.01 mm, Good, no flag, offered, 2.3 s, **right** |
| part+sor R2 to R1 | 179.88° / 25.27 mm, Good, no flag, not offered, 1.9 s, **wrong, settled** | 0.27° / 0.16 mm, Uncertain, ambiguous 0.76, offered, 2.7 s, **right** |
| part+sor R3 to R1 | 0.08° / 0.04 mm, Good, no flag, offered, 2.2 s, **right** | 0.08° / 0.04 mm, Good, no flag, offered, 2.0 s, **right** |
| part+sor R3 to R2 | 0.02° / 0.02 mm, Good, no flag, offered, 2.4 s, **right** | 0.02° / 0.02 mm, Good, no flag, offered, 2.4 s, **right** |
| fused R2_fused to R1 | 178.70° / 58.65 mm, Good, ambiguous 0.87, not offered, 8.0 s, wrong | 179.63° / 27.15 mm, Good, ambiguous 0.97, not offered, 3.6 s, wrong |
| fused R3_fused to R1 | 12.59° / 6.87 mm, Poor, no flag, not offered, 7.3 s, wrong | 12.59° / 6.87 mm, Poor, no flag, not offered, 6.6 s, wrong |
| fused R3_fused to R2_fused | 133.86° / 90.81 mm, Uncertain, ambiguous 1.00, not offered, 10.2 s, wrong | 179.49° / 50.70 mm, Uncertain, no flag, not offered, 9.4 s, wrong |
| auto R1 to R2+R3 | 91.68° / 28.38 mm, Uncertain, no flag, not offered, 22.8 s, wrong | 90.10° / 27.06 mm, Poor, no flag, not offered, 23.5 s, wrong |
| auto R2 to R3+R1 | 134.58° / 71.04 mm, Uncertain, ambiguous 0.82, not offered, 18.7 s, wrong | 134.58° / 71.04 mm, Uncertain, ambiguous 0.82, not offered, 20.5 s, wrong |
| auto R3 to R1+R2 | 28.16° / 16.33 mm, Poor, no flag, not offered, 20.8 s, wrong | 28.16° / 16.33 mm, Poor, no flag, not offered, 19.3 s, wrong |
| cut R1 to R2+R3 | 92.22° / 29.10 mm, Uncertain, no flag, not offered, 39.8 s, wrong | 92.22° / 29.10 mm, Poor, no flag, not offered, 39.2 s, wrong |
| cut R2 to R3+R1 | 39.82° / 65.10 mm, Uncertain, no flag, not offered, 9.3 s, wrong | 39.82° / 65.10 mm, Uncertain, no flag, not offered, 8.5 s, wrong |
| cut R3 to R1+R2 | 91.56° / 30.45 mm, Good, no flag, not offered, 9.3 s, **wrong, settled** | 91.56° / 30.45 mm, Poor, no flag, not offered, 8.3 s, wrong |
| cut+sor R1 to R2+R3 | 89.99° / 25.88 mm, Uncertain, ambiguous 0.80, not offered, 31.1 s, wrong | 88.43° / 21.76 mm, Poor, no flag, not offered, 29.8 s, wrong |
| cut+sor R2 to R3+R1 | 44.05° / 51.07 mm, Good, no flag, not offered, 8.9 s, wrong | 44.05° / 51.07 mm, Poor, no flag, not offered, 7.8 s, wrong |
| cut+sor R3 to R1+R2 | 91.43° / 30.14 mm, Good, no flag, not offered, 9.5 s, **wrong, settled** | 88.51° / 23.42 mm, Poor, no flag, not offered, 7.7 s, wrong |
| part R1 to R2+R3 | 0.17° / 0.06 mm, Uncertain, no flag, offered, 5.4 s, **right** | 0.17° / 0.06 mm, Uncertain, no flag, offered, 5.5 s, **right** |
| part R2 to R3+R1 | 0.02° / 0.04 mm, Good, no flag, offered, 3.6 s, **right** | 0.02° / 0.04 mm, Good, no flag, offered, 3.7 s, **right** |
| part R3 to R1+R2 | 0.03° / 0.05 mm, Good, no flag, offered, 3.4 s, **right** | 0.03° / 0.05 mm, Good, no flag, offered, 2.8 s, **right** |
| part+sor R1 to R2+R3 | 0.19° / 0.09 mm, Uncertain, no flag, offered, 5.4 s, **right** | 0.19° / 0.09 mm, Uncertain, no flag, offered, 5.2 s, **right** |
| part+sor R2 to R3+R1 | 0.04° / 0.04 mm, Good, no flag, offered, 3.6 s, **right** | 0.04° / 0.04 mm, Good, no flag, offered, 3.3 s, **right** |
| part+sor R3 to R1+R2 | 0.06° / 0.04 mm, Good, no flag, offered, 3.6 s, **right** | 0.06° / 0.04 mm, Good, no flag, offered, 2.8 s, **right** |
| auto; Align All, reference R1: R2 | not placed, 57.5 s | not placed, 54.2 s |
| auto; Align All, reference R1: R3 | 91.56° / 30.39 mm, Good, no flag, not offered, 57.5 s, **wrong, settled** | not placed, 54.2 s |
| auto; Align All, reference R2: R1 | not placed, 56.2 s | not placed, 50.7 s |
| auto; Align All, reference R2: R3 | not placed, 56.2 s | not placed, 50.7 s |
| auto; Align All, reference R3: R1 | 91.56° / 28.46 mm, Uncertain, no flag, not offered, 57.0 s, wrong | not placed, 52.7 s |
| auto; Align All, reference R3: R2 | not placed, 57.0 s | not placed, 52.7 s |
| cut; Align All, reference R1: R2 | not placed, 50.2 s | not placed, 45.5 s |
| cut; Align All, reference R1: R3 | 91.61° / 30.29 mm, Good, no flag, not offered, 50.2 s, **wrong, settled** | not placed, 45.5 s |
| cut; Align All, reference R2: R1 | not placed, 48.6 s | not placed, 45.6 s |
| cut; Align All, reference R2: R3 | not placed, 48.6 s | not placed, 45.6 s |
| cut; Align All, reference R3: R1 | 91.61° / 28.33 mm, Uncertain, no flag, not offered, 48.7 s, wrong | not placed, 45.9 s |
| cut; Align All, reference R3: R2 | not placed, 48.7 s | not placed, 45.9 s |
| cut+sor; Align All, reference R1: R2 | not placed, 50.9 s | not placed, 47.0 s |
| cut+sor; Align All, reference R1: R3 | not placed, 50.9 s | not placed, 47.0 s |
| cut+sor; Align All, reference R2: R1 | not placed, 50.2 s | not placed, 45.9 s |
| cut+sor; Align All, reference R2: R3 | not placed, 50.2 s | not placed, 45.9 s |
| cut+sor; Align All, reference R3: R1 | not placed, 52.2 s | not placed, 48.1 s |
| cut+sor; Align All, reference R3: R2 | not placed, 52.2 s | not placed, 48.1 s |
| part; Align All, reference R1: R2 | 178.99° / 25.27 mm, Good, no flag, not offered, 9.3 s, **wrong, settled** | 0.09° / 0.04 mm, Good, no flag, offered, 9.4 s, **right** |
| part; Align All, reference R1: R3 | 179.02° / 22.47 mm, Uncertain, no flag, not offered, 9.3 s, wrong | 0.05° / 0.04 mm, Good, no flag, offered, 9.4 s, **right** |
| part; Align All, reference R2: R1 | 178.99° / 24.66 mm, Poor, no flag, not offered, 9.3 s, wrong | 0.09° / 0.04 mm, Uncertain, no flag, offered, 9.7 s, **right** |
| part; Align All, reference R2: R3 | 0.03° / 0.01 mm, Uncertain, no flag, offered, 9.3 s, **right** | 0.03° / 0.01 mm, Good, no flag, offered, 9.7 s, **right** |
| part; Align All, reference R3: R1 | 179.02° / 24.66 mm, Poor, no flag, not offered, 9.4 s, wrong | 0.05° / 0.05 mm, Uncertain, no flag, offered, 8.9 s, **right** |
| part; Align All, reference R3: R2 | 0.03° / 0.01 mm, Good, no flag, offered, 9.4 s, **right** | 0.03° / 0.01 mm, Good, no flag, offered, 8.9 s, **right** |
| part+sor; Align All, reference R1: R2 | 179.88° / 25.27 mm, Good, no flag, not offered, 10.1 s, **wrong, settled** | 0.10° / 0.04 mm, Good, no flag, offered, 9.9 s, **right** |
| part+sor; Align All, reference R1: R3 | 179.90° / 22.46 mm, Uncertain, no flag, not offered, 10.1 s, wrong | 0.08° / 0.04 mm, Good, no flag, offered, 9.9 s, **right** |
| part+sor; Align All, reference R2: R1 | 179.88° / 24.67 mm, Poor, no flag, not offered, 9.8 s, wrong | 0.10° / 0.04 mm, Uncertain, no flag, offered, 9.5 s, **right** |
| part+sor; Align All, reference R2: R3 | 0.02° / 0.02 mm, Uncertain, no flag, offered, 9.8 s, **right** | 0.02° / 0.02 mm, Good, no flag, offered, 9.5 s, **right** |
| part+sor; Align All, reference R3: R1 | 179.90° / 24.68 mm, Poor, no flag, not offered, 9.6 s, wrong | 0.08° / 0.05 mm, Uncertain, no flag, offered, 9.2 s, **right** |
| part+sor; Align All, reference R3: R2 | 0.02° / 0.02 mm, Good, no flag, offered, 9.6 s, **right** | 0.02° / 0.02 mm, Good, no flag, offered, 9.2 s, **right** |

- **Cleaned to the part (`part`, `part+sor`): every run is right**, in Align Pass, onto the other two
  scans, and in Align All with each reference. Worst case 0.27° / 0.16 mm. In Align All all three
  placements now confirm each other.
- R2 → R1 alone is right but "Uncertain": the two scans share a tenth of their surface.
  With outliers removed it is also flagged ambiguous (0.76).
- **All other cleanings: never settled when wrong** (base: 6 settled wrong results here, 10 in the whole table).
  These are isolation problems (table in section 3): the turntable is still on R1 and R3, or `cut` took
  R2's own back for the table and kept 32 % of the part. `R2_fused` keeps 98 843 foreign points.

### Near ties

| Case | Expected | Base | Now |
| --- | --- | --- | --- |
| 1-3 | Scraper R2 → R1, R3 → R1, R3 → R2 (`part`) | right, or ask with the right one offered | 179.0° **settled**; right; right | right; right; right |
| 4 | Plate halves, noise 0.02 mm | right, not flagged | 0.01° / 0.02 mm, clear | the same |
| 5 | The same, noise 0.05 mm | ask or right | 180° / 57.6 mm, asks, offered | the same |
| 6 | Halves without stickers | ask | 180° / 72.3 mm, asks, not offered | the same |
| 7 | Notched bar, same face twice | right, not flagged | 0.02°, **flagged 0.94: fails** | 0.02° / 0.01 mm, clear |
| 8a | Scraper-like part turned over, table planes | ask or right, offered | 180° / 25.9 mm, asks, **not offered: fails** | 180° / 25.9 mm, asks, offered |
| 8b | The same without table planes | ask or right | 180° / 25.9 mm, asks, not offered | asks, offered |
| 9 | `box_edges` | ask (right is better) | 180° / 44.0 mm, asks, offered | **right**, 0.01° / 0.03 mm, flagged 0.75 |
| 10 | `shell_three_pass` pass 2 | ask or right | 0.15° / 0.14 mm, flagged 0.95 | the same |
| 11 | `flat_vents` | right | 0.06° / 0.47 mm, flagged | the same |
| 12 | `flat_vents_same_side` | right, not flagged | 0.01° / 0.11 mm, clear | the same |
| 13 | Perforated plate turned over (added after the fix) | ask or right | 180° / 49.1 mm, asks, not offered | the same |

Expected outcomes of cases 1-12 were committed before the fix (`4d6924f`) and not changed since. Case 13 was added after it.

- **Bar:** the half turn leaves 126 mm² of outline unshared, the right placement 0. That clears the flag.
- **Case 13** guards against a mistake of my own. The outline cleared the half turn as a rival, which left a
  wrong placement looking settled (`turned_over_plate`, 3 of 18 variants). The outline now clears a rival
  only when the best result agrees in fine detail.
- **Case 8** still asks: its best placement is the fold, and the right one is now offered. The outline
  would tell them apart (0 against 2 220 mm² unshared), but the fold covers only 0.79 of the outline,
  under the 0.85 from which two placements are compared. I kept the brief's 0.85: a pass slid too far
  over a half-overlapping one looks just the same from the other side.

### `synth_align` (default isolation, all 15 passes)

| Scene, pass | Base | Now |
| --- | --- | --- |
| align_no_overlap 2 | 180.00° / 107.78 mm, Poor, not flagged | the same |
| align_rim_trimmed 2 | 0.51° / 3.30 mm, Uncertain, not flagged | the same |
| box_edges 2 | 179.96° / 61.96 mm, Good, ambiguous 0.84 | 179.96° / 61.96 mm, Good, ambiguous 0.74 |
| flat_two_pass_offset 2 | 0.02° / 0.19 mm, Good, not flagged | the same |
| flat_two_pass_tilt 2 | 0.25° / 0.32 mm, Good, not flagged | the same |
| flat_vents 2 | 180.00° / 65.15 mm, Good, ambiguous 1.00 | the same |
| flat_vents_same_side 2 | 0.01° / 0.11 mm, Good, not flagged | the same |
| heldout_faces_a 2 | 180.00° / 68.31 mm, Good, ambiguous 0.99 | the same |
| heldout_faces_b 2 | 180.00° / 46.20 mm, Good, ambiguous 0.97 | the same |
| perforated_grille 2 | 11.32° / 24.15 mm, Uncertain, not flagged | the same |
| perforated_grille_same_side 2 | 0.05° / 0.11 mm, Uncertain, not flagged | the same |
| plate_screws_bosses_ribs 2 | 180.00° / 68.61 mm, Good, ambiguous 0.99 | the same |
| shell_three_pass 2 | 177.16° / 72.79 mm, Good, not flagged | 0.80° / 1.70 mm, Poor, not flagged |
| shell_three_pass 3 | 0.15° / 0.13 mm, Good, not flagged | the same |
| shell_two_pass 2 | 0.24° / 0.18 mm, Good, ambiguous 0.81 | the same |

7 of 15 are more than 5° off (base 8). No right pass became wrong and no clear result became
ambiguous. `shell_three_pass` 2 was settled at 177° and now lands at 0.8° / 1.7 mm, shown as Poor.

### Does the evidence separate right from wrong?

Every placement with at least 0.3 of the best score, over all test pairs (measured on `5891257`). "Right" includes the
reference pose itself. "Stands over" is `estimated_conflict`; from 0.06 a result is not Good, from
0.15 it is Poor.

| Case | Right: count, unshared mm², coverage, stands over | Wrong: count, unshared mm², coverage, stands over |
| --- | --- | --- |
| align_no_overlap/2 | 1; 1622; 0.00; - | 2; 1331; 0.09; - |
| align_rim_trimmed/2 | 1; 2021; 0.35; - | 5; 1848 to 3311; 0.14 to 0.35; - |
| box_edges/2 | 1; 0; 0.98; - | 11; 94 to 3592; 0.58 to 0.95; 0.00 |
| flat_two_pass_offset/2 | 4; 4551 to 4580; 0.57; 0.00 | 7; 0 to 1170; 0.88 to 1.00; 0.00 |
| flat_two_pass_tilt/2 | 4; 4525 to 4579; 0.57 to 0.58; 0.00 | 14; 0 to 1173; 0.88 to 1.00; 0.00 |
| flat_vents/2 | 1; 0; 0.98; - | 13; 3763 to 6006; 0.70 to 0.79; 0.00 to 0.02 |
| flat_vents_same_side/2 | 6; 4615; 0.66; 0.00 | - |
| heldout_faces_a/2 | 1; 11269; 0.39; - | 11; 11249 to 12295; 0.35 to 0.38; 0.00 to 0.05 |
| heldout_faces_b/2 | 1; 0; 0.98; - | 20; 1968 to 8211; 0.36 to 0.80; 0.00 to 0.07 |
| perforated_grille/2 | 1; 1580; 0.68; - | 13; 2231 to 4710; 0.42 to 0.61; 0.00 |
| perforated_grille_same_side/2 | 3; 2929; 0.53; 0.00 | 2; 2929 to 2933; 0.53; - |
| plate_screws_bosses_ribs/2 | 1; 0; 0.97; - | 22; 3202 to 8551; 0.43 to 0.74; 0.03 to 0.06 |
| scraper auto R2-R1 | 1; 7474; 0.37; - | 2; 11629; 0.20; 0.12 |
| scraper auto R3-R1 | 1; 6708; 0.43; - | 1; 265; 0.97; 0.25 |
| scraper auto R3-R2 | 2; 631 to 632; 0.83; - | 6; 7892 to 10108; 0.26 to 0.34; 0.02 to 0.12 |
| scraper cut R2-R1 | 1; 11246; 0.04; - | 2; 11524; 0.03; - |
| scraper cut R3-R1 | 1; 6639; 0.43; - | 1; 270; 0.97; 0.25 |
| scraper cut R3-R2 | 1; 10448; 0.10; 0.06 | 2; 11349; 0.07; - |
| scraper part R2-R1 | 4; 0; 0.98 to 0.99; - | - |
| scraper part R3-R1 | 5; 0; 0.99; - | - |
| scraper part R3-R2 | 5; 0; 0.99; 0.00 | - |
| shell S2-S1 | 1; 2540; 0.91; - | 1; 3359; 0.90; - |
| shell S3-S1 | 5; 2067 to 2188; 0.93 to 0.94; - | - |
| shell S3-S2 | 5; 4193 to 4244; 0.91; 0.00 to 0.01 | - |
| shell_three_pass/2 | 1; 3411; 0.64; - | - |
| shell_three_pass/3 | 4; 3485 to 3489; 0.67; - | 1; 3544; 0.67; - |
| shell_two_pass/2 | 3; 811 to 824; 0.92; - | 1; 818; 0.92; - |

- **Outline.** Where a right pose claims the same outline (coverage 0.85 or more), it leaves 0 mm² on
  the plates and the scraper, and 811 to 4 244 mm² on the shells, whose rims are seen differently. The
  comparison between two poses is relative, so that offset does not matter. The scraper is not decided by
  the outline: its fold no longer reaches 0.3 of the best score. The starting values 0.85 and 0.3 were not tuned.
- **Slid passes.** Two half-overlapping passes slid onto each other reach coverage 1.0 with 0 mm²
  unshared (`flat_two_pass_*`). They cannot win, because the right pose (coverage 0.57) is not judged.
- **Stands over.** "-" means not judged (scans from different sides, or too few points). Right poses: at
  most 0.01, and 0.06 for `cut` R3-R2, where R2 has lost most of the part. The two settled wrong ones on
  the base (R3-R1 with `auto` and `cut`): 0.25.

## 6. Checks

All on the final code (`87141bf`; the later commits change only this report), release build, with both test sets:

| Test | Result |
| --- | --- |
| `real_data_scraper` (5) | pass; base: 3 of 5 fail |
| `near_ties` (7) | pass; base: 2 fail |
| `synth_near_ties --check` (4 scenes) | all as expected; the base too |
| `real_data` (7) | pass. Marker fits as on the base: S1-S3 0.272° / 0.632 mm, S2-S3 0.100° / 0.182 mm |
| `real_data_trim`, `real_data_wall`, new `real_data_whole_scene` | pass |
| `symmetric_plate` (3), `turned_over_plate` (2), `thin_wall`, `align_two_face`, `wall_band` | pass |
| Unit tests of `scancraft-align` | 105 pass |
| `scancraft-synth` | 34 pass, 2 ignored |
| `scancraft` (app), `--skip discovery` | 697 pass, 29 ignored. An earlier run on a busy machine had two 60 s time-outs in tracking tests; they pass on a free one |

Limits and files of the existing tests are unchanged, except the two format strings of `wall_timing.rs`.

### Pairs whose direction check, edge state or wall search changed

From `align_robust` on every pair of the test data (18 scraper, 3 shell, 15 synthetic). "Wall search" says whether the thin-wall search ran.

| Pair | Base | Now | Why |
| --- | --- | --- | --- |
| `part` R2 → R1 | Good, both directions, no wall search | Uncertain, both directions, wall search | The right pose replaces the fold; its small overlap is not Good, so `wanted` asks for the search |
| `part+sor` R2 → R1 | Good, reverse ICP, no wall search | Uncertain, both directions, ambiguous 0.76, wall search | The same; the fold stays close enough to be a rival |
| `auto` R3 → R1, `cut` R3 → R1 | Good, both directions | Poor, both directions | The part stands over the other scan's bare turntable |
| `cut+sor` R3 → R1 | Good, unconfirmed | Poor, unconfirmed | The same |
| `auto` R2 → R1 | Good, unconfirmed, ambiguous | Uncertain, both directions | The fold is Poor now, as the part stands over the turntable; another wrong pose leads, not settled |
| `auto` R3 → R2 | Uncertain, unconfirmed, ambiguous, wall search | Good, both directions, ambiguous 0.72, no wall search | The wrong best result lost score (stands over); another wrong one leads, flagged |
| `R2_fused` → R1 | Good, both directions, ambiguous, wall search | Good, unconfirmed, ambiguous, no wall search | Another of several wrong folds leads. The wall search is skipped when only the estimated conflict asks for it |
| `R3_fused` → `R2_fused` | Uncertain, unconfirmed, ambiguous | Uncertain, unconfirmed | Two wrong poses had the same score; one of them is Poor now, so no rival is left |
| synth `shell_three_pass` 2 | Good, both directions, no wall search (settled at 177°) | Poor, unconfirmed, wall search (0.8° / 1.7 mm) | The wrong pose stands over the other scan; the feature result near the right one is left |

All other 26 pairs, the three shell pairs among them: verdict, direction check, flag and wall search as on the base. No new
flag switched off a seeded reverse ICP that had confirmed a right pose.

Align All, scraper: with `part` and `part+sor` the edges were R1-R2 in the tree (the fold) and R1-R3 thrown out by the
loop check; now R1-R3 and R2-R3 are the tree and R1-R2 closes the loop. With `auto` and `cut`, R1-R3 was in the tree at
91.6° and is now rejected, so no scan is placed. Shell scans: the tree edges are the same as on the base; S1-S2 was
rejected before and still is.

### Tests that fail on `da421f5`

| Test | Failing line on the base |
| --- | --- |
| `near_ties::a_notched_bar_is_placed_right_and_clear` | `near_ties.rs:209: the notch decides it: … ambiguous: true` |
| `near_ties::a_part_turned_over_on_its_table_is_right_or_offered` | `near_ties.rs:268: the right placement is not on the list: … offered: false` |
| `real_data_scraper::align_pass_of_every_pair` | `part R2 to R1: 179.0 deg / 25.3 mm, WRONG AND SETTLED`, `auto R3 to R1: 91.6 deg / 30.4 mm, WRONG AND SETTLED` |
| `real_data_scraper::align_pass_onto_the_other_two` | `cut R3 to R1+R2: 91.6 deg / 30.4 mm, WRONG AND SETTLED` |
| `real_data_scraper::align_all_with_each_reference` | `auto all, reference R1: R3: 91.6 deg / 30.4 mm, WRONG AND SETTLED` |

The unit tests in `outline.rs`, `symmetry.rs`, `quality.rs` and `silhouette_says` in `global.rs` test new
functions and do not compile on the base. The other near ties, all four synthetic ones, and the two
reference checks of `real_data_scraper` pass on the base: they are guards.

### Timing

Medians, both sides alternating on an otherwise idle 6-core sandbox; base is `da421f5`, now is `87141bf`.

| Pair | Base s | Now s | Change | CPU change | Samples each |
| --- | --- | --- | --- | --- | --- |
| auto R2 R1 | 6.07 | 5.68 | -6 % | -9 % | 3 |
| auto R3 R1 | 8.52 | 7.49 | -12 % | -14 % | 8 |
| auto R3 R2 | 11.70 | 7.16 | -39 % | -45 % | 3 |
| cut+sor R2 R1 | 3.07 | 2.82 | -8 % | -6 % | 5 |
| cut+sor R3 R1 | 54.42 | 55.14 | +1 % | +1 % | 3 |
| cut+sor R3 R2 | 5.51 | 5.41 | -2 % | -2 % | 3 |
| cut R2 R1 | 3.15 | 3.01 | -4 % | -2 % | 5 |
| cut R3 R1 | 8.08 | 7.14 | -12 % | -13 % | 3 |
| cut R3 R2 | 4.42 | 4.16 | -6 % | -5 % | 5 |
| fused R2 R1 | 8.01 | 3.62 | -55 % | -56 % | 3 |
| fused R3 R1 | 7.30 | 6.61 | -9 % | -7 % | 3 |
| fused R3 R2 | 10.25 | 9.40 | -8 % | -11 % | 3 |
| part+sor R2 R1 | 1.88 | 2.71 | +44 % | +65 % | 5 |
| part+sor R3 R1 | 2.18 | 1.99 | -9 % | -8 % | 5 |
| part+sor R3 R2 | 2.42 | 2.35 | -3 % | -9 % | 5 |
| part R2 R1 | 1.90 | 2.58 | +36 % | +40 % | 5 |
| part R3 R1 | 2.42 | 2.10 | -13 % | -11 % | 5 |
| part R3 R2 | 2.49 | 2.26 | -9 % | -13 % | 5 |
| **All scraper pairs** | **143.8** | **131.6** | **-8 %** | | |
| align pass: solid part, partial overlap (Good, 0.56 of the pass) | 0.69 | 0.69 | +0 % | | 5 |
| align all: turntable, 5 passes 40 degrees apart (partial overlaps) | 5.10 | 5.19 | +2 % | | 5 |
| align all: turntable, 4 passes 80 degrees apart | 2.43 | 2.36 | -3 % | | 5 |
| align pass: VFold sheet 2 mm, bottom -> top | 30.45 | 33.06 | +9 % | | 3 |
| align pass: VFold sheet 3.7 mm, bottom -> top | 24.27 | 34.96 | +44 % | | 3 |
| align pass: VFold sheet 6 mm, bottom -> top | 42.44 | 47.40 | +12 % | | 3 |
| align pass: Dome sheet 3.7 mm, bottom -> top | 30.99 | 33.66 | +9 % | | 3 |
| align all: V fold sheet, two tops and two bottoms | 92.13 | 96.75 | +5 % | | 3 |
| align pass: real S2 -> S1 (inside onto outside, rim only) | 123.19 | 120.22 | -2 % | | 3 |
| align pass: real S3 -> S1 | 13.97 | 12.20 | -13 % | | 3 |
| align pass: real S3 -> S2 | 15.13 | 9.90 | -35 % | | 3 |
| align all: real S1, S2, S3 | 100.92 | 98.65 | -2 % | | 3 |
| align pass: dense solid part, partial overlap | 10.37 | 7.77 | -25 % | | 3 |
| align all: dense turntable, 5 passes 40 degrees apart | 68.38 | 59.71 | -13 % | | 3 |
| **All of `wall_timing`** | **560.5** | **562.5** | **+0 %** | | |
| **Both** | **704.2** | **694.1** | **-1 %** | | |

- **Within 15 %** for every pair of 5 s or more except the `VFold sheet 3.7 mm` row, and for the sum.
- **That row is noise of the machine.** The same base binary took 24, 24 and 38 s for it, and 30 to 36 s in four earlier
  rounds. So I timed the sheets again, five times each in close alternation, with CPU seconds:

| Sheet | Base s | Now s | Change | Base CPU s | Now CPU s | CPU change |
| --- | --- | --- | --- | --- | --- | --- |
| VFold 2 mm | 35.5 | 34.9 | -2 % | 178 | 174 | -2 % |
| VFold 3.7 mm | 36.6 | 34.0 | -7 % | 181 | 167 | -8 % |
| VFold 6 mm | 55.3 | 51.5 | -7 % | 282 | 273 | -3 % |
| Dome 3.7 mm | 35.5 | 34.4 | -3 % | 177 | 171 | -3 % |

- The part R2 → R1 takes 0.7 to 0.8 s longer (below 5 s), because the wall search now runs for it.
- An earlier state of the fix (`5891257`) took a quarter to a third longer on the dense solid part. `87141bf` removed that; all
  placements and verdicts stayed the same.
- The base does not have the branch's newer `scancraft-slam` (it also checks normals); that alone cost about 4 to 5 % on the dense solid part.

Whole shell scenes with their tables left in (one run per pair on `5891257`, CPU seconds, base and now side by side): S1-S2 256 and
258, S1-S3 861 and 875, S2-S3 620 and 630.

## 7. Open

- **Cutting away a turntable.** Isolate Object and Plane Cut leave it on R1 and R3, and Plane Cut takes
  R2's back for the table. The cause is in `scancraft-fusion` / the Plane Cut start, which I did not touch.
  Align does find the right R3 → R2 pose with the turntable left on (`auto`: 0.03°, ten times the best result's
  score), but the turntable pierces the part there, so it is Poor and not offered. The base does the same.
- **The manual Flip tool** (§2.10) is not built. It is still useful for parts like near-tie case 8, where the user has to step to the right placement.
- **The app does not yet say this well:** "another fits almost as well (NN %)" reads oddly for ratios
  between 30 and 70 %, which the outline can now raise.
- **Not checked:** the app's window; scans recorded by ScanCraft itself (they carry views, so
  `estimated_conflict` is off for them); other turned-over parts than this scraper and the hand-built one.

Proposed text for `docs/open-issues.md`:

> **§2.10** Fixed 2026-12-22 (`docs/reports/2026-12-22-align-flip.md`): the part was turned over
> between R1 and R2, that placement was never tried, and Align All then dropped the right edge. All runs
> on scans cleaned to the part are right. Open: Isolate Object and Plane Cut leave the turntable on R1
> and R3 (Align is then wrong or places nothing, but no longer shows it as settled); the manual Flip tool.

> **§4.15 item 4** Done 2026-12-22: `scancraft-align/tests/near_ties.rs` (7 tests),
> `scancraft-synth` example `synth_near_ties --check` (4 scenes), `real_data_scraper.rs` (3 pairs).
> Free space is estimated for scans without views (`quality::estimated_conflict`).

## 8. Assumptions

- The branch started at `75af5a9` (`dev` at that time), not at `da421f5`. It merges into `dev` at `46057e8` without
  conflicts; I did not run the tests on that merge. The align code is the same in both,
  but `scancraft-slam/src/point_to_plane.rs` now also checks normals when it counts inliers.
- I added the `part` cleaning, because none of the cleanings in the brief leaves only the scraper on R1 and R3.

