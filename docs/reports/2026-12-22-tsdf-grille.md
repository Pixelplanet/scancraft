# TSDF fusion: why surface grows into the openings of a grille, and is there a cure

2026-12-22, corrected 2026-12-23 after an independent review (§9) · branch `agent/tsdf-grille` (base
`754da9b`) · synthetic data only, no scanner, not used by the app. Follow-up to
`2026-12-22-tsdf-stage1.md`. Tuning seeds 1-8 only; the gate seeds 201-208 were read, not used to choose
anything, and no seed from 301 was run.

Words used here: "TSDF" is the new volume fusion, "surfels" are today's fused points. "Small pose error" is
level N of the comparison (0.2 mm and 0.06° per axis in every frame), "larger pose error" is level R
(0.45 mm and 0.10°).

## 1. Answer

**By the plan's rule: stop.** The best change that has a sound reason still leaves several dense cases
outside a limit, and the plan allows a fix round only if exactly one case fails, by less than one margin. The
rule was not changed.

**But the owner should know what stopping gives up.** The cases that stop it are judged at the small pose
error. There the TSDF is about as good as the best surfel setting. At the larger pose error it is far
better:

| Same eight parts (1, 4, 9, 12, 16, 17, 18, 23), seeds 1-2 (*) | Coverage, small error | Coverage, larger error | False area, small / larger |
| --- | --- | --- | --- |
| TSDF as it is | 95.1 % | **91.6 %** | 20 / 25 mm² |
| TSDF, views flatter than 65° do not vote | 95.4 % | **91.7 %** | 2 / 10 mm² |
| Surfels, app default (0.5 mm points, 0.7 mm triangles) | 91.2 % | 82.1 % | 38 / 121 mm² |
| Surfels, best at the small error (0.3 / 0.4) | 94.8 % | 79.4 % | 5 / 125 mm² |
| Surfels, best at the larger error (0.3 / 0.7) | 93.3 % | 82.1 % | 11 / 91 mm² |

(*) Surfels at the small error in cases 18 and 23: seed 2 only.

Which error is closer to real scans? In a recorded Full-field + Marker pass the points of single frames
lay 0.32 mm (median) from the laser surface (`2026-12-11-ff-marker-quality.md`, §4). The simulated
frames lie 0.19 mm from the true surface at the small error and 0.31 mm at the larger one. The recorded number
also contains the error of the laser reference, so the truth is somewhat lower, but the small error would only
fit if the reference itself were about 0.26 mm off. **So the larger error is probably closer to
reality.** That is one recording, not a proof.

**The grilles:**

- The false surface is **real**, not a counting error, and appears even with perfect depth and poses.
- **Two causes together:** beside an opening the surface direction read from one frame is wrong, and a vote
  reaches 1.2 mm behind a face without any check that the face exists there. Removing only one does not
  help enough (§3).
- **The 65° limit clears both grilles at the small error**, measured against the best surfels as the plan
  asks. (Against the app default case 17 still misses p95, only because that mesh leaves the hard spots empty,
  §5.) It does not cure the missing coverage in cases 16 and 18 or the area inside the part in case 4, which
  is why the rule still says stop.

**The quick win is withdrawn.** The first version proposed 0.5 mm triangles for High Detail depth passes.
That gains 1-4 points on fins at the small error, but at the larger one it loses coverage in 25 of 30 runs
and more than doubles the open edges (§6). The app's defaults should stay. Whoever scans thin fins with good
poses can already set "Triangle size" by hand.

**Recommendation**

1. Stop, as the rule says: no GPU version, no app work, no fix round on new synthetic seeds. Seeds from
   301 stay unused.
2. One thing could overturn this, and only the owner can decide it, because the plan has recorded passes
   only after a "go": fuse a recorded pass that has a laser reference offline, with the 65° limit, against the
   app default and 0.3 mm points, and write the limits down before. More synthetic runs cannot settle which
   pose error is the real one. Changing the rule now, with these numbers known, would not be honest.

Success was defined before any code was changed: cases 9 and 17 inside their false-area and p95 limits,
16 and 18 inside their coverage limit, nothing else newly outside, at least 1 point of gain left on thin
parts, and a reason that does not come from the scores. Not reached.

## 2. Where the false surface is

The part is a 2 mm plate with 1.5 mm holes, 3 mm holes and 2 x 9 mm slots. "False" counts surface more
than 0.75 mm from the true part. Seed 1, `tsdf`, small pose error:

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
Case 17: ragged skins halfway down most 3 mm holes that leave only a small gap in the middle. Share of the
opening area that is blocked (mean of seeds 1-8, small error), and 3 mm holes that are less than a quarter open
(seeds 1-2):

| | App default surfels | Best surfels (0.3 mm points, 0.4 mm triangles) | `tsdf` | `tsdf`, 65° limit |
| --- | --- | --- | --- | --- |
| Case 9 | 73 % | 56 % | 49 % | 42 % |
| Case 17 | 88 % | 58 % | 92 % | 58 % |
| Case 9, 3 mm holes nearly closed, of 36 | 6 | 0 | 0 | 0 |
| Case 17, 3 mm holes nearly closed, of 36 | 25 | 0 | 30 | 0 |

**Is it the counting?** Partly, in the other direction. In a 1.5 mm hole nothing can be 0.75 mm from the
wall, so closed small holes are never counted, for any method. All methods close them (97-99 of 99, seeds
1-2), also with the 65° limit.

**Is it the mesher?** Not for the TSDF's own mesh: the fusion itself calls grid points in the openings
"inside the part" (949 in case 9, 2,455 in case 17, at least 0.4 mm from the true part), and the mesher only
draws round them. The app's Reconstruct, run on the same vertices (`tsdf_points`), removes nearly all of it in
case 9 (49 to 0.2 mm²) and nothing in case 17 (98 to 99 mm²). The loose flakes explain two thirds of that; why
the rest goes too is not known. It is no way out: in the gate run `tsdf_points` fails in cases 4, 16, 17, 18
and 23.

## 3. Cause

Of the grid points in the openings that count as "inside", practically all were decided by the plate's
two faces (948 of 949 in case 9, 2,450 of 2,455 in case 17). The hole walls had no or almost no votes there.
Two things must come together:

1. **The direction is mixed across the rim.** It is taken from pixels two to each side, so beside an opening
   it mixes face, wall and gap, and a wall pixel looks like a slightly sunken piece of the face. Share of
   the pixels whose direction is more than 30° wrong (seed 1):

   | | Case 9 | Case 17 | Case 9, no noise at all | Case 17, no noise at all |
   | --- | --- | --- | --- | --- |
   | more than 1 mm from an opening | 4 % | 4 % | 2 % | 2 % |
   | within 1 mm of an opening | 28 % | 28 % | 25 % | 25 % |
   | on the walls of the openings | 78 % | 84 % | 79 % | 85 % |

2. **A vote reaches behind a face where there is no face.** Each vote reaches 1.2 mm behind its surface, and
   for most grid points nothing checks that the surface goes on above them. In a 2 mm plate the votes of both
   faces meet in the middle of the opening. Hardly any view looks through and measures something behind, so
   nothing votes "empty".

Each cause alone keeps the false surface alive. False area in mm², seed 1 ("check": a vote counts only if the
depth image shows the same surface, facing the same way, above the grid point):

| | Case 9 | Case 17 | Case 9, perfect depth and poses | Case 17, perfect depth and poses |
| --- | --- | --- | --- | --- |
| unchanged | 49 | 98 | 56 | 45 |
| true directions | 20 | 88 | 53 | 57 |
| check | 48 | 81 | 45 | 38 |
| **both** | **0** | **1.4** | **0** | **0** |

"True directions" are read from the simulated part; a scanner does not have them.

Other single changes, seed 1 (false area in mm² / coverage in %; limits: 12 in case 9, 18 in case 17):

| Change | Case 9 | Case 17 | Reading |
| --- | --- | --- | --- |
| none | 49 / 91.8 | 98 / 83.3 | |
| both cures above | 0 / 97.8 | 1.4 / 90.4 | |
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

Better directions from real data were tried two ways, with the check: the best flat window in one
frame, and planes fitted through the points of all frames. False area in case 9 / 17: 27-96 / 79-106 mm² and
1-3 / 26-69 mm². Neither clears case 17, and together with a view limit they broke cases 8, 9 or 18.

## 4. Missing coverage in cases 16 and 18

The same two causes. Points of coverage lost, seed 1:

| | 16 `tsdf` | 16 best surfels | 18 `tsdf` | 18 best surfels |
| --- | --- | --- | --- | --- |
| all | 3.31 | 2.34 | 3.78 | 2.27 |
| within 0.4 mm of an outer edge | 2.05 | 1.27 | 1.87 | 0.98 |
| at the foot of a fin | 0.72 | 0.33 | 0.49 | 0.32 |
| surface lies too deep (corner rounded off) | 1.24 | 0.43 | 1.28 | 0.65 |

Large faces are not the problem. With the true directions and the check the coverage rises from
96.7 to 97.7 % (16) and from 96.2 to 97.3 % (18), which is inside the limit (97.2 in both), though 18 then
has too much open edge (171 mm, limit 150). The directions obtainable from the data reach at best 97.2 and
96.8 %, so 18 stays outside.

This holds for the small error only. At the larger one the TSDF leads in both cases: 93.3 against 86.6 % (16)
and 91.4 against 86.2 % (18), two seeds, best of five surfel settings.

## 5. The one sound change

**Views flatter than a limit do not vote.** At a flat angle one pixel covers several grid cells and cannot
show a small opening. Asking that a pixel covers at most two cells gives 60° at 300 mm; 65° was tried as the
milder form. Published methods treat steep views with the same caution: Curless and Levoy (1996) and
Splietker and Behnke (2019) give them less weight, and the first also limit how far a surface may reach
behind itself.

Small pose error. Seeds 1-4 were used to choose, 5-8 to check cases 9, 16, 17 and 18. Cells: coverage % /
p95 mm / open edge mm / false area mm². The rule asks for both of the last two columns.

| Case (seeds) | Today | 65° | Limits missed against the best surfels (the plan's baseline) | Limits missed against the app default |
| --- | --- | --- | --- | --- |
| 9 (8) | 91.6 / 0.172 / 39 / 63.7 | 92.6 / 0.184 / 36 / 1.4 | none | none |
| 17 (8) | 82.6 / 0.251 / 0 / 98.0 | 84.3 / 0.213 / 0 / 14.2 | none | p95 by 0.023 ± 0.010 mm, see below |
| 16 (8) | 96.4 / 0.147 / 60 / 0.0 | 96.2 / 0.144 / 88 / 0.0 | **coverage by 0.56 ± 0.13 points** | none |
| 18 (8) | 95.8 / 0.153 / 110 / 0.0 | 95.8 / 0.158 / 154 / 0.0 | **coverage by 1.32 ± 0.07 points**; open edge undecided | open edge undecided (12 ± 15 mm) |
| 4 (4) | 98.0 / 0.129 / 60 / 0.0 | 97.7 / 0.147 / 108 / 0.0 | **area inside the part by 56 ± 27 mm²** | none |
| 8 (4) | 98.1 / 0.124 / 56 / 5.8 | 97.9 / 0.137 / 89 / 6.1 | none on average; area inside the part undecided | none |
| 1 (4) | 98.5 / 0.149 / 10 / 6.6 | 98.4 / 0.151 / 4 / 0.0 | none | none |
| 7 (4) | 97.9 / 0.130 / 47 / 0.0 | 97.8 / 0.144 / 78 / 0.0 | none | none |
| 12 (4) | 99.7 / 0.078 / 0 / 0.0 | 99.7 / 0.091 / 0 / 0.0 | none | none |
| 23 (4) | 97.1 / 0.135 / 41 / 0.0 | 97.3 / 0.128 / 67 / 0.0 | none | none |

- **Against the app default** the 65° version gains 1.9-8.7 points of coverage in eight of the ten cases
  (12 and 18: 0.0 and 0.2).
- **The p95 miss in case 17 comes from surface the other mesh does not have.** p95 is taken only where a mesh
  has surface. The app default has surface on 79-81 % of the seen spots and skips the hard ones; the TSDF has it
  on 87-88 %. On the spots both cover (seeds 5-8) the TSDF is 0.028 ± 0.004 mm *inside* the limit. Counted over
  all seen spots it has more surface at every distance: within 0.1 / 0.25 / 0.5 mm 76 / 84 / 87 %
  against 73 / 78 / 79 %. The rule stays as it is, but the owner should know that its p95 favours a mesh with
  holes.
- **The rule compares with two surfel settings;** the plan had only the best one. The app default was added in
  stage 1, and that still waits for the owner's word. It does not matter for the answer: 16 and 18 fail
  against the plan's own baseline.
- **Check seeds 5-8 alone say the same:** case 9 has 0.9 mm² and holds; case 17 has 15 mm²; 16 and 18 are
  0.52 ± 0.23 and 1.24 ± 0.14 points short.
- **60° instead of 65°** (seeds 1-4): case 17 falls to 1.9 mm², but 18 loses more (95.4 %, 189 mm of open
  edge) and 16 too (96.2 %).

**What the limit costs**

- Longer open edges on fins and more area inside the part: case 4 87 to 119 mm² (already outside the limit
  without the change), case 8 10 to 36 mm², probably because fewer good votes stand against the bad ones.
- Case 3 (fins, all round, small error): with 65° 98.16 to 98.05 %, p95 0.119 to 0.130 mm, open edge 58 to
  102 mm (seeds 1-3). With 60° 98.24 to 97.82 %, 0.120 to 0.142 mm, 59 to 132 mm (seed 1).
- At the larger error nothing on average (95.7 % with and without it, six cases, five seeds), but fins scanned
  all round lose: case 3 95.7 to 94.2 % and 48 to 115 mm² inside the part, case 4 93.5 to 91.4 % and case 18
  91.4 to 90.5 % (two seeds). Fins scanned from one side gain 0.7 points (case 23) or nothing (case 16).
- No code was committed for this: by the rule it is not an improvement overall.

**The larger error in the six cases the plan judges there** (2, 3, 12, 13, 23, 24; seeds 1-5):

| | Coverage % | p95 mm | Open edge mm | False area mm² | Inside the part mm² |
| --- | --- | --- | --- | --- | --- |
| TSDF as it is | **95.7** | **0.201** | **20** | 4 | **14** |
| TSDF, 65° | **95.7** | 0.208 | 37 | **2** | 27 |
| Surfels 0.5 / 0.7 (app default) | 84.9 | 0.320 | 204 | 74 | 194 |
| Surfels 0.5 / 0.5 | 85.0 | 0.321 | 204 | 137 | 174 |
| Surfels 0.3 / 0.7 | 85.9 | 0.332 | 166 | 62 | 219 |
| Surfels 0.3 / 0.5 | 84.3 | 0.347 | 362 | 60 | 249 |
| Surfels 0.3 / 0.4 | 82.4 | 0.354 | 668 | 62 | 275 |

- No limit fails here for either TSDF version; a few are still open with five seeds.
- **The lead is no shift of the whole scan.** With every mesh first moved onto the true part as a whole, the
  TSDF has 95.9 %, the app default 85.1 % and 0.3 / 0.7 has 86.7 %.
- The surfels vary strongly from seed to seed (case 24, app default: 42 to 91 %), the unchanged TSDF by 4
  points at most.
- The grille is not clean at this error either: case 17 keeps 148 mm² of false area, 44 with the 65° limit
  (app default 128). In the cases the plan does not judge there (two seeds) case 17 misses p95 by 0.03 mm
  without the 65° limit, case 4 has too many doubled layers (0.07 points over, 0.09 with the 65° limit), and with
  it also too much area inside the part (24 mm² over); 9 and 17 are then 0.03 points over in doubled layers.

**The lead grows step by step with the pose error** (mean of cases 3, 9 and 23, seeds 1-3; case 9 has two at
the largest error):

| Pose error per axis | Single frame's distance from the surface | TSDF | TSDF, 65° | Best surfels run here |
| --- | --- | --- | --- | --- |
| 0.20 mm / 0.06° | 0.19 mm | 95.7 % | 96.0 % | 94.7 % |
| 0.28 mm / 0.073° | 0.22 mm | 95.1 % | 95.6 % | 93.0 % |
| 0.37 mm / 0.087° | 0.26 mm | 94.2 % | 94.6 % | 89.4 % |
| 0.45 mm / 0.10° | 0.31 mm | 92.9 % | 93.1 % | 81.8 % |

(Surfel settings: 0.5 and 0.3 mm points with 0.7 and 0.5 mm triangles. The distance of single frames is from
case 3, seed 1; cases 9 and 17 give the same within 0.005 mm at the first and the last step.)

## 6. A finer triangle size with today's surfels: no quick win

"Points" is the spacing of the fused points: 0.5 mm is Standard, 0.3 mm High Detail, both exist in the app.
Today's triangle size is 0.7 mm, and 0.35 mm only for High Detail laser passes.

**Small pose error.** Mean of the ten cases (1, 4, 7, 8, 9, 12, 16, 17, 18, 23). **Cases 8, 18 and 23 have one
seed only**, case 9 four, the others two:

| Points / triangles (mm) | Coverage % | p95 mm | Open edge mm | False area mm² | Inside the part mm² | Roughness ° | Triangles |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0.5 / 0.7 (today) | 92.1 | .174 | 180 | 46 | 145 | 1.8 | 84,000 |
| 0.5 / 0.5 | 93.8 | .163 | 193 | **83** | 45 | 2.2 | 155,000 |
| 0.5 / 0.4 | 94.0 | .162 | 201 | **73** | 22 | 2.5 | 220,000 |
| 0.3 / 0.7 | 93.7 | .176 | 86 | 12 | 136 | 2.3 | 119,000 |
| 0.3 / 0.5 | 95.2 | .163 | 131 | 7 | 56 | 3.0 | 208,000 |
| 0.3 / 0.4 | 95.3 | .161 | 189 | 5 | 28 | 3.3 | 276,000 |

- **The triangle size gives the gain on fins.** 0.7 to 0.5 mm: case 4 92.2 to 97.1 %, case 16 94.9 to
  97.2 %, case 23 93.2 to 97.0 % (one seed), the others (7, 8, 18) 1.2-2.2 points.
- **The point spacing gives the gain in grilles.** 0.5 to 0.3 mm: case 9 84 to 89 %, case 17 79 to 84 %, and
  false area 102 to 15 and 78 to 16 mm².

**Larger pose error: the gain is gone.** The table is in §5. Going from 0.7 to 0.5 mm triangles, 30 runs (six
cases, five seeds):

| Points | Coverage | Worse coverage | Longer open edge | Larger p95 | More false area |
| --- | --- | --- | --- | --- | --- |
| 0.3 mm | 85.9 to 84.3 % | 25 of 30 | 30 of 30 | 27 of 30 | 14 of 30 |
| 0.5 mm | 84.9 to 85.0 % | 16 of 30 | 18 of 30 | 21 of 30 | 29 of 30 |

Six other cases (1, 4, 9, 16, 17, 18, two seeds) agree: with 0.3 mm points coverage falls in 10 of 12 runs and
the open edge grows in 12 of 12. The fins this was meant for (4, 16, 18) lose 0.8, 1.5 and 1.9 points.

**Where it turns.** Change of coverage from 0.7 to 0.5 mm triangles with 0.3 mm points, cases 3, 9 and 23: +1.2
± 0.4 points at 0.20 mm of pose error, +1.2 ± 0.5 at 0.28 mm, +0.1 ± 0.5 at 0.37 mm, -1.1 ± 0.4 at
0.45 mm. So it pays only while single frames lie closer than about 0.25 mm to the surface.

**Cost.** Mean of cases 4, 9 and 12, five runs each in turn on five threads, medians. The PC was busy, but the
runs of one setting differ by less than 40 %, so the comparison holds:

| Points / triangles (mm) | Meshing, seconds | Processor seconds | Extra memory MB | Fusing, seconds |
| --- | --- | --- | --- | --- |
| 0.5 / 0.7 | 1.6 | 6.0 | 29 | 2.8 |
| 0.5 / 0.5 | 2.4 | 9.1 | 86 | 2.8 |
| 0.5 / 0.4 | 3.2 | 11.5 | 93 | 2.8 |
| 0.3 / 0.7 | 3.3 | 14.2 | 75 | 7.2 |
| 0.3 / 0.5 | 4.0 | 16.4 | 77 | 7.2 |
| 0.3 / 0.4 | 4.6 | 18.7 | 85 | 7.2 |

Time and memory are no obstacle on parts of this size; the quality at larger pose errors is.

**Thirteen scenes through the whole app pipeline** (0.5 mm merge, no Make Solid, no alignment), which has not
been run with 0.3 mm points:

| Triangles | Truth further than 0.1 mm from the mesh | Truth missing | RMS mm | Boundary loops | Features passed | Triangles in all |
| --- | --- | --- | --- | --- | --- | --- |
| 0.7 | 15.0 % | 1.74 % | .080 | 723 | 51 | 1.45 million |
| 0.5 | 13.5 % | 1.78 % | .079 | 808 | 51 | 2.68 million |
| 0.4 | 13.1 % | 1.97 % | .075 | 1,078 | 51 | 3.86 million |

Thin fins improve most (13.4 to 10.2 to 8.6 % further than 0.1 mm away); sparse places tear a little more
(cup rim 2.8 to 3.5 to 3.9 % missing). No extra feature passes.

**Conclusion:** keep 0.7 mm as the default for Standard and High Detail depth passes. A finer size stays a
choice by hand for thin parts with good poses.

## 7. What was changed and tested

- `synth_eval --cell MM` (off by default) sets Reconstruct's triangle size for the scene evaluation. Test:
  `the_cell_option_reaches_the_mesher`.
- The switches of §3 were test code and are not in the repository. With all of them off, 40 stored
  calibration results of the committed code at the larger error came out exactly the same, and so did 99
  results of the earlier runs that were repeated.
- Tests: `scancraft-synth --lib` 69 passed, 0 failed, 2 ignored; `scancraft-tsdf` 35 passed, 0 failed. The
  correction of 2026-12-23 changes documents only. The app and the other crates were not rebuilt; nothing they
  use was changed.

## 8. Not checked

- **Recorded scans**, and with them which pose error is the real one. The simulated errors are drawn anew for
  every frame; real ones may stay the same over many frames, which could change the comparison either way.
- The larger error for cases 7, 8, 10, 11 and 14; six of the others there have two seeds only. The drift level D for
  any changed setting.
- The 65° limit at the small error outside the ten cases and case 3. **Cases 2, 3, 13 and 24 are no longer unseen**
  (case 3 was already run in the first round, the others at the larger error); 10, 11 and 14 are.
- Seeds 5-8 at the small error only for cases 9, 16, 17 and 18.
- Most rows of §3, and §2 and §4, are one seed; the effects are much larger than the spread between seeds, but
  small differences there mean nothing.
- Why the surfels lose so much more than the TSDF at the larger error, and why a finer triangle size makes more
  false area with 0.5 mm points.

## 9. What the review changed

An independent review found seven faults in the first version. All seven hold; each was checked with own runs
or the stored results.

| Finding | Check | Change |
| --- | --- | --- |
| 0.5 mm triangles lose at the larger pose error | new seeds 4-5 and six more cases agree | proposal withdrawn (§1, §6) |
| The TSDF's lead at the larger error was not mentioned | the same, also after moving each mesh onto the part, and at two errors in between | §1, §5 |
| The p95 miss of case 17 comes from surface the default does not have | recomputed | §5 |
| Wrong directions are only half the cause; the "11° median" was depth noise | direction error measured beside the openings, with and without noise | §3 |
| "Not the mesher" was argued with the wrong test | stored results | §2 |
| Case 3 had been run with the view limit | stored results, and seeds 1-3 with 65° | §5, §8 |
| Times unusable, some cases with one seed | times measured again in turn | §6 |

Two details differ from the review. The 65° limit is free at the larger error only on average: fins scanned all
round lose 0.9-2.2 points. And it does not open the 1.5 mm holes, which
every method closes.

## 10. Sources

- B. Curless, M. Levoy: A Volumetric Method for Building Complex Models from Range Images. SIGGRAPH 1996.
- M. Splietker, S. Behnke: Directional TSDF: Modeling Surface Orientation for Coherent Meshes. IROS 2019.
