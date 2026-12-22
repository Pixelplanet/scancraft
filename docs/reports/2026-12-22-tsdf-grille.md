# TSDF fusion: why surface grows into the openings of a grille, and is there a cure

2026-12-22 · branch `agent/tsdf-grille` (base `754da9b`) · synthetic data only, no scanner, not used by
the app. Follow-up to `2026-12-22-tsdf-stage1.md`. Tuning seeds 1-8 only; the gate seeds 201-208 were read,
not used to choose anything, and no seed from 301 was run.

## 1. Answer

**Stop.** Do not spend the fix round on this fusion, and do not build stage 2 on it.

- The false surface in the grilles is **real**, not a counting error, and appears even with perfect depth
  and perfect poses.
- The cause is known: at the edge of an opening the surface direction read from one depth frame is wrong,
  and the TSDF trusts that direction over 1.2 mm. The surfels only store a point there, not a band.
- One change with a sound reason clears the grille scanned all round and most of the one-sided one: **views
  flatter than about 65° do not vote.** It does not help the missing coverage in cases 16 and 18, costs case 16
  another 0.2 points and lengthens the open edges in case 18 (110 to 154 mm). Cases 16, 17 and 18 still
  miss a limit, and case 4 does on four seeds, so the plan's answer stays "worse, stop".
- **Worth doing instead: a finer triangle size with today's surfels.** 0.5 mm instead of 0.7 mm gains 1-5
  points of coverage on fins, close to what the TSDF gains there (§6).

The go / no-go rule is unchanged.

Success was defined before any code was changed: cases 9 and 17 inside their false-area and p95 limits,
16 and 18 inside their coverage limit, nothing else newly outside, at least 1 point of gain left on thin
parts, and a reason that does not come from the scores. Not reached.

## 2. Where the false surface is

The part is a 2 mm plate with 1.5 mm holes, 3 mm holes and 2 x 9 mm slots. "False" counts surface more
than 0.75 mm from the true part. Seed 1, `tsdf`:

| | Case 9, scanned all round | Case 17, scanned from one side |
| --- | --- | --- |
| False area | 49 mm² of 10,347 mm² of mesh | 98 mm² |
| Where | 40 mm² in the slots, 10 in the 3 mm holes | 67 mm² in the 3 mm holes, 32 in the slots |
| Depth | 0.5-1.5 mm below the face, in the middle of the plate | the same |
| Lying across the opening / standing in it | 19 / 30 mm² | 39 / 59 mm² |
| Joined to the part | no: 34 mm² are loose flakes under 50 mm² each | yes, all of it |
| Distance from the true surface (median / 90 % / most) | 0.92 / 1.05 / 1.48 mm | 0.90 / 1.08 / 1.38 mm |

None of it floats above, below or behind the plate, and none lies over solid material.

**What a person sees at 0.4 mm triangles.** Case 9: thin flakes, 0.3-0.5 mm wide, hanging in the slots.
Case 17: ragged skins halfway down most 3 mm holes. Share of the opening area that is blocked (mean of seeds
1-8):

| | App default surfels | Best surfels (0.3 mm points, 0.4 mm cell) | `tsdf` |
| --- | --- | --- | --- |
| Case 9 | 73 % | 56 % | 49 % |
| Case 17 | 88 % | 58 % | 92 % |

So in case 9 the TSDF grille is more open than the surfel one, although it fails the limit; in case 17 it is
the worst of the three.

**Is it the counting?** Partly, in the other direction. In a 1.5 mm hole nothing can be 0.75 mm from the
wall, so closed small holes are never counted, for any method. All methods close them.

**Is it the mesher?** No. With perfect depth and poses the same fusion still makes 56 mm² (case 9) and
45 mm² (case 17). Dropping loose flakes would hide two thirds of case 9 and nothing of case 17. That is
also why `tsdf_points` looks clean in case 9 (0.6 mm² in the gate) and not in case 17 (102 mm²).

## 3. Cause

Of the grid points inside the openings that the fusion calls "inside the part", practically all were
decided by the plate's two faces (948 of 949 in case 9, 2,450 of 2,455 in case 17). The hole walls had no
or almost no votes there.

1. A steep view sees an opening only one or two pixels wide. The surface direction is taken from pixels
   two to each side, so it mixes face, wall and gap. In these scenes the measured direction is off by 11°
   (median) and by more than 30° for a tenth of the pixels.
2. Wall pixels then look like a slightly sunken continuation of the face, and vote as that.
3. Each vote reaches 1.2 mm behind its surface. In a 2 mm plate the votes of both faces meet in the middle
   of the opening.
4. Hardly any view looks through and measures something behind, so nothing votes "empty".

Single changes, seed 1 (false area in mm², coverage in %; limits: 12 in case 9, 18 in case 17):

| Change | Case 9 | Case 17 | Reading |
| --- | --- | --- | --- |
| none | 49 / 91.8 | 98 / 83.3 | |
| **true surface directions, vote only on the same surface patch** | **0 / 97.8** | **1.4 / 90.4** | proves the cause; not available in reality |
| true directions alone | 20 / 94.6 | 88 / 86.3 | both parts are needed |
| same-patch check alone | 48 / 90.5 | 81 / 82.2 | no use with wrong directions |
| views flatter than 70° do not vote (today 80°) | 20 / 92.3 | 51 / 84.3 | |
| views flatter than 60° do not vote | 0 / 93.2 | 2.9 / 84.9 | works |
| votes weighted by view angle | 15 / 92.3 | 119 / 84.7 | in the openings only steep votes exist |
| votes reach 0.6 mm behind instead of 1.2 | 22 / 92.1 | 17 / 84.8 | but case 7: 3,670 mm² of false area |
| band 0.7 mm on both sides | 46 / 91.5 | 52 / 84.2 | case 7: 2,087 mm² |
| missing depth votes "empty" | 0 / 88.7 | 27 / 82.1 | tears 1,376 mm of open edge in case 9 |
| pixels dropped by the edge filter vote "empty" | 87 / 91.8 | 2.9 / 82.0 | case 18 loses 11 points of coverage |
| no edge filter | 227 / 91.9 | 86 / 79.8 | the filter helps |
| 25 % vote rule off | 46 / 93.0 | 100 / 84.0 | not the cause |
| 10 % instead of 25 % | 46 / 92.1 | 100 / 83.9 | the same |
| at least 5 votes | 21 / 91.8 | 37 / 81.5 | 311 mm of open edge |

Better directions from real data were tried two ways, with the same-patch check: the best flat window in one
frame, and planes fitted through the points of all frames. False area in case 9 / 17: 27-96 / 79-106 mm² and
1-3 / 26-69 mm². Neither clears case 17, and together with a view limit they broke cases 8, 9 or 18.

## 4. Missing coverage in cases 16 and 18

It has the same root. Points of coverage lost, seed 1:

| | 16 `tsdf` | 16 best surfels | 18 `tsdf` | 18 best surfels |
| --- | --- | --- | --- | --- |
| all | 3.31 | 2.34 | 3.78 | 2.27 |
| within 0.4 mm of an outer edge | 2.05 | 1.27 | 1.87 | 0.98 |
| at the foot of a fin | 0.72 | 0.33 | 0.49 | 0.32 |
| surface lies too deep (corner rounded off) | 1.24 | 0.43 | 1.28 | 0.65 |

Large faces are not the problem. With the true directions and the same-patch check the coverage rises from
96.7 to 97.7 % (16) and from 96.2 to 97.3 % (18), which is inside the limit (97.2 in both), though 18 then
has too much open edge (171 mm, limit 150). The directions obtainable from the data reach at best 97.2 and
96.8 %, so 18 stays outside.

## 5. The one sound change, and why it is not enough

**Views flatter than a limit do not vote.** At a flat angle one pixel covers several grid cells and cannot
show a small opening. Asking that a pixel covers at most two cells gives 60° at 300 mm; 65° was tried as the
milder form. Published methods treat steep views with the same caution: Curless and Levoy (1996) and
Splietker and Behnke (2019) give them less weight, and the first also limit how far a surface may reach
behind itself.

Against the unchanged limits, level N. Seeds 1-4 were used to choose, 5-8 to check cases
9, 16, 17 and 18. Cells: coverage % / p95 mm / open edge mm / false area mm².

| Case | Today | 65° | Limits missed with 65° |
| --- | --- | --- | --- |
| 9 (8 seeds) | 91.6 / 0.172 / 39 / 63.7 | 92.6 / 0.184 / 36 / 1.4 | none |
| 17 (8 seeds) | 82.6 / 0.251 / 0 / 98.0 | 84.3 / 0.213 / 0 / 14.2 | p95, by 0.023 ± 0.010 mm (app default) |
| 16 (8 seeds) | 96.4 / 0.147 / 60 / 0.0 | 96.2 / 0.144 / 88 / 0.0 | coverage, by 0.56 ± 0.13 points (best surfels) |
| 18 (8 seeds) | 95.8 / 0.153 / 110 / 0.0 | 95.8 / 0.158 / 154 / 0.0 | coverage, by 1.32 ± 0.07 points (best surfels); open edge undecided |
| 4 (4 seeds) | 98.0 / 0.129 / 60 / 0.0 | 97.7 / 0.147 / 108 / 0.0 | area inside the part, by 56 ± 27 mm² (best surfels) |
| 8 (4 seeds) | 98.1 / 0.124 / 56 / 5.8 | 97.9 / 0.137 / 89 / 6.1 | none on average; area inside the part undecided |
| 1 (4 seeds) | 98.5 / 0.149 / 10 / 6.6 | 98.4 / 0.151 / 4 / 0.0 | none |
| 7 (4 seeds) | 97.9 / 0.130 / 47 / 0.0 | 97.8 / 0.144 / 78 / 0.0 | none |
| 12 (4 seeds) | 99.7 / 0.078 / 0 / 0.0 | 99.7 / 0.091 / 0 / 0.0 | none |
| 23 (4 seeds) | 97.1 / 0.135 / 41 / 0.0 | 97.3 / 0.128 / 67 / 0.0 | none |

- **The check seeds 5-8 alone say the same:** case 9 has 0.9 mm² and holds; case 17 has 15 mm² but misses p95
  by 0.033 ± 0.009 mm; 16 and 18 are 0.52 ± 0.23 and 1.24 ± 0.14 points short of their coverage limit.
- **60° instead of 65°** (seeds 1-4): case 17 falls to 1.9 mm², but 18 loses more (95.4 %, 189 mm of open
  edge) and 16 too (96.2 %).
- Case 4 already misses its limit for area inside the part on these seeds without the change (87 mm²) and
  gets worse with it (119 mm²). In the gate run it was near its limit (75 against 70 mm² for the best surfels).
- Case 8 (some frames badly placed) stays inside on average, but the area inside the part grows from 10 to
  36 mm², probably because fewer good votes stand against the bad ones.
- No code was committed for this: it is not an improvement overall.

If the owner still wants the fix round: this is the change to run (`MIN_COS` 0.42 instead of 0.17), with
fresh seeds from 301. Expect 9 to pass, 16 and 18 to fail on coverage, and 17 to miss p95 by a little.

## 6. Quick win: a finer triangle size with today's surfels

"Points" is the spacing of the fused points: 0.5 mm is Standard, 0.3 mm High Detail, both exist in the app.
Today's triangle size is 0.7 mm, and 0.35 mm only for High Detail laser passes. Mean of the ten cases (1, 4,
7, 8, 9, 12, 16, 17, 18, 23), one to four seeds each:

| Points / triangles (mm) | Coverage % | p95 mm | Open edge mm | False area mm² | Inside the part mm² | Roughness ° | Triangles | Meshing s | Memory MB |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0.5 / 0.7 (today) | 92.1 | .174 | 180 | 46 | 145 | 1.8 | 84,000 | 4 | 26 |
| 0.5 / 0.5 | 93.8 | .163 | 193 | **83** | 45 | 2.2 | 155,000 | 9 | 80 |
| 0.5 / 0.4 | 94.0 | .162 | 201 | **73** | 22 | 2.5 | 220,000 | 5 | 95 |
| 0.3 / 0.7 | 93.7 | .176 | 86 | 12 | 136 | 2.3 | 119,000 | 9 | 74 |
| **0.3 / 0.5** | **95.2** | .163 | 131 | 7 | 56 | 3.0 | 208,000 | 10 | 72 |
| 0.3 / 0.4 | 95.3 | .161 | 189 | 5 | 28 | 3.3 | 276,000 | 9 | 76 |

Seconds are medians on a busy PC, and the memory is the extra peak of a small test part; both are rough. Fusing
0.3 mm points took 11-13 s instead of 5 s.

- **The triangle size gives the gain on fins.** 0.7 to 0.5 mm: case 4 92.2 to 97.1 %, case 16 94.9 to
  97.2 %, case 23 93.2 to 97.0 %, the others (7, 8, 18) 1.2-2.2 points. 0.4 mm adds only 0.1-0.2 points for 30-40 %
  more triangles.
- **The point spacing gives the gain in grilles.** 0.5 to 0.3 mm: case 9 84 to 89 %, case 17 79 to 84 %, and
  false area 102 to 15 and 78 to 16 mm².
- **Costs.** With 0.5 mm points a finer triangle size makes *more* false area, not less (46 to 83 mm²; case 8
  147 to 264). The surface gets rougher, and a file 1.8 to 2.5 times as large.

Thirteen scenes through the whole app pipeline (0.5 mm merge, no Make Solid, no alignment) show a smaller
gain:

| Triangles | Truth further than 0.1 mm from the mesh | Truth missing | RMS mm | Boundary loops | Features passed | Triangles in all |
| --- | --- | --- | --- | --- | --- | --- |
| 0.7 | 15.0 % | 1.74 % | .080 | 723 | 51 | 1.45 million |
| 0.5 | 13.5 % | 1.78 % | .079 | 808 | 51 | 2.68 million |
| 0.4 | 13.1 % | 1.97 % | .075 | 1,078 | 51 | 3.86 million |

Thin fins improve most (13.4 to 10.2 to 8.6 % further than 0.1 mm away); sparse places tear a little more
(cup rim 2.8 to 3.5 to 3.9 % missing). No extra feature passes.

**Proposal for the owner, not changed here:**

1. High Detail depth passes (0.3 mm points) get 0.5 mm triangles instead of 0.7. Every score improves on
   average except the open edge against 0.3 / 0.7 and the roughness. This is the safest step.
2. Standard passes stay at 0.7 mm by default. The finer size is a choice for thin parts, because it also
   brings out more false area.

Both need a look at recorded passes before they become a default.

## 7. What was changed and tested

- `synth_eval --cell MM` (off by default) sets Reconstruct's triangle size for the scene evaluation. Test:
  `the_cell_option_reaches_the_mesher`.
- The switches of §3 were test code and are not in the repository. With all of them off they gave the stored
  calibration result of case 9 exactly.
- Tests: `scancraft-synth --lib` 69 passed, 0 failed, 2 ignored; `scancraft-tsdf` 35 passed, 0 failed. The
  app and the other crates were not rebuilt; nothing they use was changed.

## 8. Not checked

- Levels R and D (larger pose errors) and the cases outside the ten above, for any changed setting.
- Seeds 5-8 only for cases 9, 16, 17 and 18, and only for the 65° limit.
- Most rows of §3, and §2 and §4, are one seed; the effects are much larger than the spread between seeds, but
  small differences there mean nothing.
- Recorded scans. Real depth edges may be worse or better than the model's.
- Why a finer triangle size makes more false area with 0.5 mm points.

## 9. Sources

- B. Curless, M. Levoy: A Volumetric Method for Building Complex Models from Range Images. SIGGRAPH 1996.
- M. Splietker, S. Behnke: Directional TSDF: Modeling Surface Orientation for Coherent Meshes. IROS 2019.
