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
  was settled at 91.6°. Such a placement is now Poor or Uncertain. It is still not *right*: that needs the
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
| `outline.rs` `silhouette_match` | Unshared area and coverage of the two outer outlines, as specified in the brief, and the part of that area that *contradicts* the placement: one scan has a side wall that ends the part there, the other carries on across it and ends at a side wall further out |
| `global.rs` `robust_impl` | The turned-over starts are tried whatever the best result looks like. The other alternatives are now also tried when a feature result that is not Poor lies somewhere else |
| `global.rs` `finish` | The outline decides only between a placement it does not contradict (below 8 mm²) and one it does. Such a rival replaces the best result from a ratio of 0.7 on, if its fine detail is no worse, and else makes it ambiguous (from 0.3). A contradicted rival no longer counts as ambiguity, if the best result agrees in fine detail and no worse than the rival. The opening check goes first |
| `quality.rs` `estimated_conflict` | For passes without views: the share of surface one scan puts above what the other one shows there, seen from the side its surfaces face. It never chooses between placements. It only lowers the verdict of the one chosen: from 0.06 on to Uncertain, and to Poor above 0.15 if both scans stand over each other. Not used when the two scans were taken from different sides, or for a placement through a wall |

No fields were added to `Candidate`, `Quality` or `RobustAlignment`, and no `Symmetry` variant.
`graph.rs` (D) and `isolation.rs` (E) are unchanged: nothing showed a need. The gate (C) was opened after the review (section 9). Of B, I left out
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
| auto R2 to R1 | 179.74° / 25.28 mm, Good, ambiguous 0.71, not offered, 6.1 s, wrong | 179.74° / 25.28 mm, Uncertain, ambiguous 0.71, not offered, 5.0 s, wrong |
| auto R3 to R1 | 91.56° / 30.39 mm, Good, no flag, not offered, 8.5 s, **wrong, settled** | 91.56° / 30.39 mm, Poor, no flag, not offered, 5.6 s, wrong |
| auto R3 to R2 | 103.11° / 63.28 mm, Uncertain, ambiguous 0.86, not offered, 11.7 s, wrong | 103.11° / 63.28 mm, Uncertain, ambiguous 0.86, not offered, 9.8 s, wrong |
| cut R2 to R1 | 175.20° / 60.51 mm, Uncertain, no flag, not offered, 3.1 s, wrong | 175.20° / 60.51 mm, Uncertain, no flag, not offered, 2.9 s, wrong |
| cut R3 to R1 | 91.64° / 30.54 mm, Good, no flag, not offered, 8.1 s, **wrong, settled** | 91.64° / 30.54 mm, Poor, no flag, not offered, 6.5 s, wrong |
| cut R3 to R2 | 172.92° / 109.08 mm, Poor, no flag, not offered, 4.4 s, wrong | 172.92° / 109.08 mm, Poor, no flag, not offered, 4.6 s, wrong |
| cut+sor R2 to R1 | 179.51° / 79.29 mm, Good, ambiguous 1.00, not offered, 3.1 s, wrong | 179.51° / 79.29 mm, Good, ambiguous 1.00, not offered, 2.9 s, wrong |
| cut+sor R3 to R1 | 91.49° / 30.31 mm, Good, no flag, not offered, 54.4 s, wrong | 91.49° / 30.31 mm, Poor, no flag, not offered, 42.1 s, wrong |
| cut+sor R3 to R2 | 106.40° / 48.97 mm, Poor, no flag, not offered, 5.5 s, wrong | 106.40° / 48.97 mm, Poor, no flag, not offered, 4.4 s, wrong |
| part R2 to R1 | 178.99° / 25.27 mm, Good, no flag, not offered, 1.9 s, **wrong, settled** | 0.27° / 0.15 mm, Uncertain, no flag, offered, 2.6 s, **right** |
| part R3 to R1 | 0.05° / 0.04 mm, Good, no flag, offered, 2.4 s, **right** | 0.05° / 0.04 mm, Good, no flag, offered, 2.1 s, **right** |
| part R3 to R2 | 0.03° / 0.01 mm, Good, no flag, offered, 2.5 s, **right** | 0.03° / 0.01 mm, Good, no flag, offered, 2.4 s, **right** |
| part+sor R2 to R1 | 179.88° / 25.27 mm, Good, no flag, not offered, 1.9 s, **wrong, settled** | 0.27° / 0.16 mm, Uncertain, ambiguous 0.96, offered, 2.8 s, **right** |
| part+sor R3 to R1 | 0.08° / 0.04 mm, Good, no flag, offered, 2.2 s, **right** | 0.08° / 0.04 mm, Good, no flag, offered, 2.0 s, **right** |
| part+sor R3 to R2 | 0.02° / 0.02 mm, Good, no flag, offered, 2.4 s, **right** | 0.02° / 0.02 mm, Good, no flag, offered, 2.3 s, **right** |
| fused R2_fused to R1 | 178.70° / 58.65 mm, Good, ambiguous 0.87, not offered, 8.0 s, wrong | 178.70° / 58.65 mm, Poor, ambiguous 0.87, not offered, 7.7 s, wrong |
| fused R3_fused to R1 | 12.59° / 6.87 mm, Poor, no flag, not offered, 7.3 s, wrong | 12.59° / 6.87 mm, Poor, no flag, not offered, 5.7 s, wrong |
| fused R3_fused to R2_fused | 133.86° / 90.81 mm, Uncertain, ambiguous 1.00, not offered, 10.2 s, wrong | 133.86° / 90.81 mm, Uncertain, ambiguous 1.00, not offered, 8.0 s, wrong |
| auto R1 to R2+R3 | 91.68° / 28.38 mm, Uncertain, no flag, not offered, 22.8 s, wrong | 91.68° / 28.38 mm, Poor, no flag, not offered, 23.5 s, wrong |
| auto R2 to R3+R1 | 134.58° / 71.04 mm, Uncertain, ambiguous 0.82, not offered, 18.7 s, wrong | 134.58° / 71.04 mm, Uncertain, ambiguous 0.82, not offered, 20.5 s, wrong |
| auto R3 to R1+R2 | 28.16° / 16.33 mm, Poor, no flag, not offered, 20.8 s, wrong | 28.16° / 16.33 mm, Poor, no flag, not offered, 19.3 s, wrong |
| cut R1 to R2+R3 | 92.22° / 29.10 mm, Uncertain, no flag, not offered, 39.8 s, wrong | 92.22° / 29.10 mm, Poor, no flag, not offered, 39.2 s, wrong |
| cut R2 to R3+R1 | 39.82° / 65.10 mm, Uncertain, no flag, not offered, 9.3 s, wrong | 39.82° / 65.10 mm, Uncertain, no flag, not offered, 8.5 s, wrong |
| cut R3 to R1+R2 | 91.56° / 30.45 mm, Good, no flag, not offered, 9.3 s, **wrong, settled** | 91.56° / 30.45 mm, Poor, no flag, not offered, 8.3 s, wrong |
| cut+sor R1 to R2+R3 | 89.99° / 25.88 mm, Uncertain, ambiguous 0.80, not offered, 31.1 s, wrong | 89.99° / 25.88 mm, Poor, ambiguous 0.80, not offered, 29.8 s, wrong |
| cut+sor R2 to R3+R1 | 44.05° / 51.07 mm, Good, no flag, not offered, 8.9 s, wrong | 44.05° / 51.07 mm, Uncertain, no flag, not offered, 7.8 s, wrong |
| cut+sor R3 to R1+R2 | 91.43° / 30.14 mm, Good, no flag, not offered, 9.5 s, **wrong, settled** | 91.43° / 30.14 mm, Poor, no flag, not offered, 7.7 s, wrong |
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
  With outliers removed it is also flagged ambiguous (0.96).
- **All other cleanings: never settled when wrong** (base: 6 settled wrong results here, 10 in the whole table).
  These are isolation problems (table in section 3): the turntable is still on R1 and R3, or `cut` took
  R2's own back for the table and kept 32 % of the part. `R2_fused` keeps 98 843 foreign points.

### Near ties

| Case | Expected | Base | Now |
| --- | --- | --- | --- |
| 1-3 | Scraper R2 → R1, R3 → R1, R3 → R2 (`part`) | right, or ask with the right one offered | 179.0° **settled**; right; right | right; right; right |
| 4 | Plate halves, noise 0.02 mm | right, not flagged | 0.01° / 0.02 mm, clear | the same |
| 5 | The same, noise 0.05 mm | ask or right | 180° / 57.6 mm, asks, offered | 178° / 53.2 mm, asks, offered |
| 6 | Halves without stickers | ask | 180° / 72.3 mm, asks, not offered | the same |
| 7 | Notched bar, same face twice | right, not flagged | 0.02°, **flagged 0.94: fails** | 0.02° / 0.01 mm, clear |
| 8a | Scraper-like part turned over, table planes | ask or right, offered | 180° / 25.9 mm, asks, **not offered: fails** | 180° / 25.9 mm, asks, offered |
| 8b | The same without table planes | ask or right | 180° / 25.9 mm, asks, not offered | asks, offered |
| 9 | `box_edges` | ask (right is better) | 180° / 44.0 mm, asks, offered | the same, and Uncertain |
| 10 | `shell_three_pass` pass 2 | ask or right | 0.15° / 0.14 mm, flagged 0.95 | the same |
| 11 | `flat_vents` | right | 0.06° / 0.47 mm, flagged | the same |
| 12 | `flat_vents_same_side` | right, not flagged | 0.01° / 0.11 mm, clear | the same |
| 13 | Perforated plate turned over (added after the fix) | ask or right | 180° / 49.1 mm, asks, not offered | the same |

Expected outcomes of cases 1-12 were committed before the fix (`4d6924f`) and not changed since. Case 13 was added after it.

- **Bar:** the notch contradicts the half turn and nothing contradicts the right placement. That clears the flag.
- **Case 13** guards against a mistake of my own. The outline cleared the half turn as a rival, which left a
  wrong placement looking settled (`turned_over_plate`, 3 of 18 variants). The outline now clears a rival
  only when the best result agrees in fine detail.
- **Case 9** was right on `87141bf` only because the estimated conflict ranked placements. That is gone (section 9).
- **Case 8** still asks: its best placement is the fold, and the right one is now offered. The outline
  would tell them apart (0 against 2 220 mm² unshared), but the fold covers only 0.79 of the outline,
  under the 0.85 from which two placements are compared. I kept the brief's 0.85: a pass slid too far
  over a half-overlapping one looks just the same from the other side.

### `synth_align` (default isolation, all 15 passes)

| Scene, pass | Base | Now |
| --- | --- | --- |
| align_no_overlap 2 | 180.00° / 107.78 mm, Poor, not flagged | the same |
| align_rim_trimmed 2 | 0.51° / 3.30 mm, Uncertain, not flagged | the same |
| box_edges 2 | 179.96° / 61.96 mm, Good, ambiguous 0.84 | the same |
| flat_two_pass_offset 2 | 0.02° / 0.19 mm, Good, not flagged | the same |
| flat_two_pass_tilt 2 | 0.25° / 0.32 mm, Good, not flagged | the same |
| flat_vents 2 | 180.00° / 65.15 mm, Good, ambiguous 1.00 | the same |
| flat_vents_same_side 2 | 0.01° / 0.11 mm, Good, not flagged | the same |
| heldout_faces_a 2 | 180.00° / 68.31 mm, Good, ambiguous 0.99 | the same |
| heldout_faces_b 2 | 180.00° / 46.20 mm, Good, ambiguous 0.97 | the same |
| perforated_grille 2 | 11.32° / 24.15 mm, Uncertain, not flagged | the same |
| perforated_grille_same_side 2 | 0.05° / 0.11 mm, Uncertain, not flagged | the same |
| plate_screws_bosses_ribs 2 | 180.00° / 68.61 mm, Good, ambiguous 0.99 | the same |
| shell_three_pass 2 | 177.16° / 72.79 mm, Good, not flagged | 177.16° / 72.79 mm, **Uncertain**, not flagged |
| shell_three_pass 3 | 0.15° / 0.13 mm, Good, not flagged | the same |
| shell_two_pass 2 | 0.24° / 0.18 mm, Good, ambiguous 0.81 | the same |

8 of 15 are more than 5° off, as on the base. No right pass became wrong and no clear result became
ambiguous. `shell_three_pass` 2 is still wrong, but no longer settled.

### Does the evidence separate right from wrong?

Every placement with at least 0.3 of the best score, over all test pairs (measured on `5891257`). "Right" includes the
reference pose itself. "Stands over" is the larger share `estimated_conflict` measures; section 4 says what follows from it.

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
  the plates and the scraper, and 811 to 4 244 mm² on the shells, whose rims are seen differently. So unshared area
  alone is no evidence against a pose. Since the review only its contradicting part counts: 0 mm² at every right
  pose of the scraper. The scraper is not decided by the outline: its fold no longer reaches 0.3 of the best score.
  The starting values 0.85 and 0.3 were not tuned.
- **Slid passes.** Two half-overlapping passes slid onto each other reach coverage 1.0 with 0 mm²
  unshared (`flat_two_pass_*`). They cannot win, because the right pose (coverage 0.57) is not judged.
- **Stands over.** "-" means not judged (scans from different sides, or too few points). Right poses: at
  most 0.01, and 0.06 for `cut` R3-R2, where R2 has lost most of the part. The two settled wrong ones on
  the base (R3-R1 with `auto` and `cut`): 0.25, and 0.11 the other way round, so both scans stand over each other.

## 6. Checks

Release build, with both test sets. Section 9 says which commit each suite ran on.

| Test | Result |
| --- | --- |
| `real_data_scraper` (5) | pass; base: 3 of 5 fail |
| `near_ties` (16, and 4 slow ones ignored by default) | pass; base: 3 fail |
| `synth_near_ties --check` (4 scenes) | all as expected; the base too |
| `real_data` (7) | pass. Marker fits as on the base: S1-S3 0.272° / 0.632 mm, S2-S3 0.100° / 0.182 mm |
| `real_data_trim`, `real_data_wall`, new `real_data_whole_scene` | pass |
| `symmetric_plate` (3), `turned_over_plate` (2), `thin_wall`, `align_two_face`, `wall_band` | pass |
| Unit tests of `scancraft-align` | 107 pass |
| `scancraft-synth` | 34 pass, 2 ignored |
| `scancraft` (app), `--skip discovery` | 697 pass, 29 ignored. An earlier run on a busy machine had two 60 s time-outs in tracking tests; they pass on a free one |

Limits and files of the existing tests are unchanged, except the two format strings of `wall_timing.rs`.

### Pairs whose direction check, edge state or wall search changed

From `align_robust` on every pair of the test data (18 scraper, 3 shell, 15 synthetic). "Wall search" says whether the thin-wall search ran.

| Pair | Base | Now | Why |
| --- | --- | --- | --- |
| `part` R2 → R1 | Good, both directions, no wall search | Uncertain, both directions, wall search | The right pose replaces the fold; its small overlap is not Good, so `wanted` asks for the search |
| `part+sor` R2 → R1 | Good, reverse ICP, no wall search | Uncertain, both directions, ambiguous 0.96, wall search | The same; the fold stays close enough to be a rival |
| `auto` R3 → R1, `cut` R3 → R1 | Good, both directions | Poor, both directions | The part stands over the other scan's bare turntable |
| `cut+sor` R3 → R1 | Good, unconfirmed | Poor, unconfirmed | The same |
| `auto` R2 → R1 | Good, unconfirmed, ambiguous | Uncertain, unconfirmed, ambiguous | The part stands over R1's bare turntable |
| `R2_fused` → R1 | Good, both directions, ambiguous | Poor, both directions, ambiguous | Both scans stand over each other |
| synth `shell_three_pass` 2 | Good, both directions (settled at 177°) | Uncertain, both directions | One scan stands over the other |
| synth `box_edges` 2 (Plane Cut isolation) | Good, ambiguous | Uncertain, ambiguous | The same |

The placements and flags of all other pairs, the three shell pairs among them, are those of the base. The estimate runs after
the direction check, so it cannot switch off a seeded reverse ICP.

Align All, scraper: with `part` and `part+sor` the edges were R1-R2 in the tree (the fold) and R1-R3 thrown out by the
loop check; now R1-R3 and R2-R3 are the tree and R1-R2 closes the loop. With `auto` and `cut`, R1-R3 was in the tree at
91.6° and is now rejected, so no scan is placed. Shell scans: the tree edges are the same as on the base; S1-S2 was
rejected before and still is.

### Tests that fail on `da421f5`

| Test | Failing line on the base |
| --- | --- |
| `near_ties::a_notched_bar_is_placed_right_and_clear` | `near_ties.rs:209: the notch decides it: … ambiguous: true` |
| `near_ties::a_part_turned_over_on_its_table_is_right_or_offered` | `near_ties.rs:268: the right placement is not on the list: … offered: false` |
| `near_ties::a_clean_looking_fold_of_a_turned_over_part_asks` (section 9) | 180.0° / 26.1 mm, settled |
| `real_data_scraper::align_pass_of_every_pair` | `part R2 to R1: 179.0 deg / 25.3 mm, WRONG AND SETTLED`, `auto R3 to R1: 91.6 deg / 30.4 mm, WRONG AND SETTLED` |
| `real_data_scraper::align_pass_onto_the_other_two` | `cut R3 to R1+R2: 91.6 deg / 30.4 mm, WRONG AND SETTLED` |
| `real_data_scraper::align_all_with_each_reference` | `auto all, reference R1: R3: 91.6 deg / 30.4 mm, WRONG AND SETTLED` |

The unit tests in `outline.rs`, `symmetry.rs`, `quality.rs` and `silhouette_says` in `global.rs` test new
functions and do not compile on the base. The other near ties, all four synthetic ones, and the two
reference checks of `real_data_scraper` pass on the base: they are guards.

### Timing

Both sides alternating (scraper, medians) or one after the other (`wall_timing`, one run each) on an otherwise idle 6-core sandbox.
Base is `da421f5`, now is `6204267`.

| Pair | Base s | Now s | Change | CPU change | Samples each |
| --- | --- | --- | --- | --- | --- |
| auto R2 R1 | 5.47 | 4.95 | -10 % | -7 % | 3 |
| auto R3 R1 | 6.01 | 5.64 | -6 % | -6 % | 3 |
| auto R3 R2 | 9.36 | 9.83 | +5 % | -7 % | 3 |
| cut R2 R1 | 3.49 | 2.93 | -16 % | -4 % | 5 |
| cut R3 R1 | 6.72 | 6.54 | -3 % | -8 % | 3 |
| cut R3 R2 | 4.64 | 4.60 | -1 % | -6 % | 5 |
| cut+sor R2 R1 | 3.09 | 2.86 | -7 % | -8 % | 5 |
| cut+sor R3 R1 | 42.47 | 42.07 | -1 % | -3 % | 1 |
| cut+sor R3 R2 | 4.83 | 4.44 | -8 % | -2 % | 3 |
| fused R2 R1 | 8.26 | 7.73 | -6 % | -7 % | 5 |
| fused R3 R1 | 6.21 | 5.73 | -8 % | -6 % | 3 |
| fused R3 R2 | 8.77 | 8.04 | -8 % | -8 % | 3 |
| part R2 R1 | 1.94 | 2.59 | +34 % | +45 % | 5 |
| part R3 R1 | 2.49 | 2.10 | -16 % | -11 % | 5 |
| part R3 R2 | 2.73 | 2.37 | -13 % | -11 % | 5 |
| part+sor R2 R1 | 1.94 | 2.81 | +45 % | +60 % | 5 |
| part+sor R3 R1 | 2.20 | 2.03 | -8 % | -9 % | 5 |
| part+sor R3 R2 | 2.43 | 2.33 | -4 % | -8 % | 5 |
| **All scraper pairs** | **123.0** | **119.6** | **-3 %** | | |
| align pass: solid part, partial overlap (Good, 0.56 of the pass) | 0.46 | 0.60 | +30 % | | 1 |
| align all: turntable, 5 passes 40 degrees apart (partial overlaps) | 3.35 | 4.53 | +35 % | | 1 |
| align all: turntable, 4 passes 80 degrees apart | 1.77 | 2.22 | +25 % | | 1 |
| align pass: VFold sheet 2 mm, bottom -> top | 25.12 | 28.38 | +13 % | | 1 |
| align pass: VFold sheet 3.7 mm, bottom -> top | 30.62 | 29.45 | -4 % | | 1 |
| align pass: VFold sheet 6 mm, bottom -> top | 43.64 | 43.20 | -1 % | | 1 |
| align pass: Dome sheet 3.7 mm, bottom -> top | 30.71 | 29.62 | -4 % | | 1 |
| align all: V fold sheet, two tops and two bottoms | 93.27 | 76.83 | -18 % | | 1 |
| align pass: real S2 -> S1 (inside onto outside, rim only) | 120.60 | 113.98 | -5 % | | 1 |
| align pass: real S3 -> S1 | 15.46 | 11.31 | -27 % | | 1 |
| align pass: real S3 -> S2 | 15.38 | 10.52 | -32 % | | 1 |
| align all: real S1, S2, S3 | 95.71 | 103.59 | +8 % | | 1 |
| align pass: dense solid part, partial overlap | 9.32 | 7.95 | -15 % | | 1 |
| align all: dense turntable, 5 passes 40 degrees apart | 62.41 | 56.15 | -10 % | | 1 |
| **All of `wall_timing`** | **547.8** | **518.3** | **-5 %** | | |
| **Both** | **670.9** | **637.9** | **-5 %** | | |

- **Within 15 %** for every pair of 5 s or more, and for the sum. The rows with one sample can be off by 10 to 20 %.
- The part R2 → R1 takes 0.6 to 0.9 s longer (below 5 s), because the wall search now runs for it.
- The three small `wall_timing` cases took 0.1 to 1.2 s longer in this one run. Before the review, five runs each showed no difference
  (-3 to +2 %). I did not repeat them, so part of this may be the search that now always runs.
- An earlier state of the fix (`5891257`) took a quarter to a third longer on the dense solid part. That is gone.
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
  between 30 and 70 %, which the outline can now raise, and for other placements shown at well over 100 % of a doubted best one.
- **Not checked:** the app's window; scans recorded by ScanCraft itself (they carry views, so
  `estimated_conflict` is off for them); other turned-over parts than this scraper and the hand-built one.

Proposed text for `docs/open-issues.md`:

> **§2.10** Fixed 2026-12-22 (`docs/reports/2026-12-22-align-flip.md`): the part was turned over
> between R1 and R2, that placement was never tried, and Align All then dropped the right edge. All runs
> on scans cleaned to the part are right. Open: Isolate Object and Plane Cut leave the turntable on R1
> and R3 (Align is then wrong or places nothing, but no longer shows it as settled); the manual Flip tool.

> **§4.15 item 4** Done 2026-12-22: `scancraft-align/tests/near_ties.rs` (20 tests),
> `scancraft-synth` example `synth_near_ties --check` (4 scenes), `real_data_scraper.rs` (3 pairs).
> Free space is estimated for scans without views (`quality::estimated_conflict`).

## 8. Assumptions

- The branch started at `75af5a9` (`dev` at that time), not at `da421f5`. It merges into `dev` at `46057e8` without
  conflicts; I did not run the tests on that merge. The align code is the same in both,
  but `scancraft-slam/src/point_to_plane.rs` now also checks normals when it counts inliers.
- I added the `part` cleaning, because none of the cleanings in the brief leaves only the scraper on R1 and R3.

## 9. Review

An independent review of `87141bf` (`da421f5` is the base) had four findings. All four hold. The
"Now" columns of sections 5 and 6 are measured on the corrected code.

| Finding | What was wrong | What changed |
| --- | --- | --- |
| 1, high | The outline counted every area that only one scan has. A patch at the rim that one scan had not seen, or a piece of the turntable beside the part, then made the *wrong* half turn look better, and could clear the flag too | An area counts only where both scans show how the part ends (section 4). A placement also has to have no worse fine detail to replace another one, or to clear its flag |
| 2, high | The estimated conflict ranked placements. A shelf that only one scan saw from above pushed the right one down to Poor | It no longer ranks. It lowers the verdict of the placement chosen without it, and only to Uncertain when just one scan stands over the other |
| 3, high | The search for a turned-over part ran only when the best result already looked suspicious. A fold can look clean | It always runs. A feature result that is not Poor and lies elsewhere now opens the search for the other alternatives too |
| 4, low | A test comment said that pairs seen from one side never use the through-opening rules. True only for parts thicker than a wall can be (8 mm) | Comment corrected. The behaviour is the base's |

Three more changes followed from these:

- **The estimate is capped at 0.16**, just above the Poor limit. A Poor result with score 0 would have made the app show
  the other placements at millions of percent. They can still read well above 100 %.
- **Which wall placements the estimate skips.** It skipped every placement with any wall pair, so 6 % of side walls exempted the
  wrong `shell_three_pass` 2 and it was settled again. Now only a wall share of 0.3 or more is exempt, the limit
  the code already used elsewhere.
- **The placement chosen without a through-wall result** is the ordinary one again, estimate included, if the wall search finds nothing.

### The review's cases

Built again from the review's description, so single numbers differ from the review's. "Asks" means wrong, but not settled.

| Case | Base | `87141bf` | Now |
| --- | --- | --- | --- |
| plate, shelf 10 mm deep seen once | 179.60° / 55.01 mm, Good, flagged 2.40, asks | 179.96° / 64.67 mm, Good, flagged 0.72, asks | 179.60° / 55.01 mm, Good, flagged 2.40, asks |
| plate, shelf 20 mm deep seen once | 0.01° / 0.00 mm, Good, right | 179.96° / 67.26 mm, Good, flagged 0.98, asks, not offered | 0.01° / 0.00 mm, Uncertain, right |
| plate, shelf 30 mm deep seen once | 0.01° / 0.01 mm, Good, right | 180.00° / 107.23 mm, Uncertain, flagged 0.80, asks, not offered | 0.01° / 0.01 mm, Uncertain, right |
| bar, notch (8, 6), unseen patches 9 x 8 | 0.01° / 0.00 mm, Good, flagged 0.95, right | 179.96° / 80.20 mm, Good, flagged 1.05, asks | 0.01° / 0.00 mm, Good, flagged 0.71, right |
| bar, notch (8, 6), unseen patches 12 x 10 | 0.01° / 0.00 mm, Good, flagged 0.97, right | 179.96° / 79.18 mm, Good, flagged 1.03, asks | 0.01° / 0.00 mm, Good, right |
| bar, notch (8, 6), unseen patches 16 x 14 | 0.02° / 0.01 mm, Good, flagged 0.99, right | 180.00° / 78.63 mm, Good, flagged 1.01, asks | 0.02° / 0.01 mm, Good, flagged 0.78, right |
| bar, notch (8, 6), unseen patches 20 x 12 | 0.01° / 0.00 mm, Good, flagged 1.00, right | 180.00° / 78.46 mm, Good, flagged 1.00, asks | 0.01° / 0.00 mm, Good, right |
| bar, notch (12, 8), unseen patches 20 x 14 | 0.01° / 0.00 mm, Good, flagged 0.97, right | 180.00° / 77.31 mm, Good, flagged 1.16, asks | 0.01° / 0.00 mm, Good, right |
| bar, notch (12, 8), unseen patches 24 x 14 | 0.01° / 0.00 mm, Good, right | 0.01° / 0.00 mm, Good, right | 0.01° / 0.00 mm, Good, right |
| bar, edge strip missing in one pass | 0.01° / 0.01 mm, Good, flagged 0.95, right | 179.91° / 79.60 mm, Uncertain, flagged 1.35, asks | 0.01° / 0.01 mm, Good, flagged 0.73, right |
| disc with a flat, unseen patches | 0.01° / 0.00 mm, Good, flagged 0.75, right | 176.56° / 63.93 mm, Good, flagged 1.41, asks | 0.01° / 0.00 mm, Good, flagged 0.75, right |
| bar, 1 sticker, unseen patches 16 x 12 | 0.01° / 0.00 mm, Good, flagged 0.83, right | 180.00° / 77.87 mm, Good, flagged 1.21, asks | 0.01° / 0.00 mm, Good, right |
| bar, 4 stickers, unseen patches 16 x 12 | 0.01° / 0.00 mm, Good, right | 0.01° / 0.00 mm, Good, flagged 0.52, right | 0.01° / 0.00 mm, Good, right |
| bar, notch (12, 8), block +6 mm beside it | 179.96° / 78.29 mm, Good, flagged 0.93, asks | 179.96° / 78.29 mm, Good, **wrong, settled** | 0.02° / 0.01 mm, Good, flagged 1.08, right |
| bar, notch (12, 8), block +0 mm beside it | 180.00° / 78.78 mm, Good, flagged 0.97, asks | 180.00° / 78.78 mm, Good, **wrong, settled** | 0.01° / 0.00 mm, Good, flagged 1.03, right |
| bar, notch (12, 8), block -2 mm beside it | 180.00° / 78.95 mm, Good, flagged 0.99, asks | 180.00° / 78.95 mm, Good, **wrong, settled** | 0.02° / 0.01 mm, Good, flagged 1.01, right |
| bar, notch (4, 3), block +6 mm beside it | 180.00° / 78.86 mm, Good, flagged 0.90, asks | 180.00° / 78.86 mm, Good, **wrong, settled** | 180.00° / 78.86 mm, Good, flagged 0.90, asks |
| bar, notch (4, 3), block -2 mm beside it | 180.00° / 79.18 mm, Good, flagged 0.95, asks | 180.00° / 79.18 mm, Good, **wrong, settled** | 180.00° / 79.18 mm, Good, flagged 0.95, asks |
| scraper-like part, 12 mm, no end wall, seeds (81, 82), with table planes | 180.00° / 26.13 mm, Good, **wrong, settled**, not offered | 180.00° / 26.13 mm, Good, **wrong, settled**, not offered | 180.00° / 26.13 mm, Good, flagged 0.83, asks |
| scraper-like part, 12 mm, no end wall, seeds (91, 92), with table planes | 180.00° / 25.85 mm, Good, **wrong, settled**, not offered | 180.00° / 25.85 mm, Good, **wrong, settled**, not offered | 180.00° / 25.85 mm, Good, flagged 0.86, asks |
| scraper-like part, 12 mm, no end wall, seeds (101, 102), with table planes | 180.00° / 25.93 mm, Good, flagged 0.86, asks | 180.00° / 25.93 mm, Good, flagged 0.86, asks | 180.00° / 25.93 mm, Good, flagged 0.86, asks |
| scraper-like part, 12 mm, no end wall, seeds (81, 82), no table planes | 180.00° / 26.13 mm, Good, **wrong, settled**, not offered | 180.00° / 26.13 mm, Good, **wrong, settled**, not offered | 180.00° / 26.13 mm, Good, flagged 0.83, asks, not offered |
| scraper-like part, 12 mm, no end wall, seeds (91, 92), no table planes | 180.00° / 25.85 mm, Good, **wrong, settled**, not offered | 180.00° / 25.85 mm, Good, **wrong, settled**, not offered | 180.00° / 25.85 mm, Good, flagged 0.86, asks |
| scraper-like part, 5 mm, no end wall, seeds (81, 82), with table planes | 180.00° / 25.10 mm, Good, flagged 0.78, asks, not offered | 180.00° / 25.10 mm, Good, flagged 0.78, asks, not offered | 180.00° / 25.10 mm, Good, flagged 0.78, asks, not offered |
| scraper-like part, 5 mm, no end wall, seeds (91, 92), with table planes | 180.00° / 24.92 mm, Good, flagged 0.78, asks, not offered | 180.00° / 24.92 mm, Good, flagged 0.78, asks, not offered | 180.00° / 24.92 mm, Good, flagged 0.78, asks, not offered |
| bar, leftover turntable 50 x 6 | 180.00° / 76.33 mm, Good, flagged 1.00, asks | 180.00° / 76.33 mm, Good, **wrong, settled** | 0.01° / 0.01 mm, Good, flagged 1.00, right |
| plate, two shelves 20 mm deep, each seen once | 0.00° / 0.00 mm, Good, right | 180.00° / 55.42 mm, Good, flagged 0.90, asks, not offered | 0.00° / 0.00 mm, Poor, right |

- **Not solved, but asking:** the turned-over part without the end wall still lands on the fold. The right placement
  is offered for the 12 mm handle on its table; not always without table planes, and not for the 5 mm handle. The same goes for the bar with
  a 4 x 3 mm notch, whose notch is smaller than the outline can see.
- **The 10 mm shelf** asks on the base as well. There the older through-opening rule picks a placement with a lower score than the right one (ratio 2.40).
- **A shelf seen by one scan only** is now right but "Uncertain" instead of Good. I accept that: the same evidence is what
  keeps a part folded onto a bare turntable from being settled (`auto` R2 → R1).

### Tests

New in `near_ties.rs`. All nine fail on `87141bf`:

| Test | `87141bf` | Now |
| --- | --- | --- |
| `a_patch_missing_at_opposite_ends_does_not_turn_a_bar` | fails | passes |
| `a_strip_missing_along_one_edge_does_not_turn_a_bar` | fails | passes |
| `patches_missing_at_the_rim_do_not_turn_a_disc` | fails | passes |
| `stickers_beat_patches_missing_at_opposite_ends` | fails | passes |
| `a_leftover_of_the_turntable_does_not_settle_a_turned_bar` | fails | passes |
| `a_block_left_beside_the_part_does_not_settle_a_turned_bar` | fails | passes |
| `a_shelf_only_one_pass_saw_does_not_turn_a_plate` | fails | passes |
| `two_shelves_each_seen_once_do_not_turn_a_plate` | fails | passes |
| `a_clean_looking_fold_of_a_turned_over_part_asks` | fails | passes |

Finding 4 is a comment, so it has no test. Four more sweeps are ignored by default; they pass too.

### Which commit was tested

The final code is `6204267`. It differs from `ad81ddb` only in which placements the estimate skips (0.3 wall share), so it can
only lower the verdict of a placement with a smaller wall share.

- On `6204267`: everything in section 6 but the three suites below: unit tests, `near_ties`, all of `real_data_scraper` (same rows as in the tables above), `real_data` (6 of 7), trim, wall, two face, symmetric plate, whole scene, the synthetic checks, `scancraft-synth`, the app, and all timings (which include the three shell pairs and the sheets).
- On `ad81ddb` only: `turned_over_plate`, `thin_wall`, `wall_band`, and `whole_scene_never_places_a_scan_wrongly` of `real_data`. They passed there; time ran out to repeat them.

### What the corrections cost

Nothing that matters in time (section 6): the scraper pairs take 3 % less than the base, `wall_timing` 5 % less. The results in `wall_timing`
are the same as the base's in every row.
