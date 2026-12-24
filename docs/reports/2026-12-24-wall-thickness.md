# How thick is the wall? Alignment through a thin wall, made honest (2026-12-24)

Branch `agent/wall-thickness`, base `b3e18096`. Scope: `crates/scancraft-align`, `apps/scancraft`. Follows
[thin-wall-align](2026-12-15-thin-wall-align.md). No scanner was used and the window was not opened. An
independent review found nine problems; they are fixed or listed in section 9, and the numbers below are from the final code.

## 1. Answer

- **The fault.** A pass that sees only the back of a gently bent sheet can lie a millimetre nearer or farther
  and fits as well. Align picked one thickness and called it Good. On a private scan (true wall
  3.0 ± 0.2 mm) it said 2.75, 4.30, 1.04 and 4.60 mm, depending on the pair and on which pass was moved.
- **Now** a placement through a wall carries a thickness *and the range the scans allow*. A wide range makes it a
  guess, in Align Pass and in Align All, and passes that hang on it inherit that.
- **A measured thickness decides it.** "Wall thickness" on the Align card takes a caliper reading and places the
  pass again with it. It is saved with the pass, and a later fit by hand keeps it.
- **The right thickness is not yet the right place.** A smooth sheet also slides along itself. The card now says how
  far: "Along the wall the place is known to about 1.8 mm" (section 4).
- **The range assumes an even wall.** On a formed part with thinner flanks a thickness called sure was up to 1.35 mm off.
- **It does not find the thickness of a gentle bend.** Nothing in such scans tells it. On the private part the
  value found is 1.5-1.7 mm with a range of 0.8-6.6 mm: still wrong, but now shown as a guess.

## 2. Why the scans cannot tell

Moving the back along the mean normal changes the gap everywhere almost alike when the facings differ little. How
little is a number: **reach**, the millimetres of thickness that 1 mm RMS of shape error in the worst pattern is worth.

| Part | Reach | 0.05 mm of shape error can hide |
| --- | --- | --- |
| Synthetic V fold (25 and 20 degree flanks) | 59-63 | about 3 mm |
| Private part | 51-52 | about 2.5 mm |
| Synthetic dome | 40-41 | about 2 mm |
| Revo shell, S2 to S1 | 13-16 | about 0.7 mm |

Best fits there and back on the private part are the same (0.9 mm for one pair, 0.5 mm for the other), so this is not
noise between directions: the shape error of the scans is worth more than the thickness.

## 3. What changed

| Where | What |
| --- | --- |
| `wall_thickness.rs` (new) | Reads the gap per 8 mm patch from both sides, and side walls (rim, openings) both passes see. Fits pose and thickness together; range = 95 % of what reach, scatter, side walls and an unevenness of 2.5 % of the wall allow, within 0.8-8 mm |
| `ThroughWall` | `range_mm`, `given_mm`, `between_mm` (a range typed in Two Sides), `sideways_mm` (how far along the wall the pass may lie); `decided()` = range at most 1.8 mm or 40 % of the thickness wide, or the given thickness lies in the range; `settled()` = decided and the faces belong together |
| Align Pass | The pose is always fitted with the thickness *held*. Both directions are joined: the surer one decides, and if they exclude each other the range spans both |
| Align All | All pairs across one wall get one thickness (`agree_on_walls`). A way through a third pass that reads a thickness outside the range widens it (`widen_walls`), but a given thickness never widens it |
| Flip, Move / Turn, Point Pairs | A fit that only a wall holds reads the thickness and holds it, or the one given before (`HandFitConfig::known_mm`, `settle_on_wall`). An open one is a guess here too |
| `ThinWallConfig::known_mm` | The measured thickness. It is searched too, but counts as the nearest standard start, so typing a number does not by itself make a placement surer |
| Two Sides | Same evidence. A typed thickness the scans clearly fit less well stays a guess |
| Refine All | Keeps the thickness of walls as placed (`RefineConfig::hold_walls`); free, it let the sheet drift (4.60 for a 3.70 mm wall) |
| App | Field and Place Again in the Align Pass and Align All proposals and in the inspector; a pass that others hang on is placed again by Align All. `--auto` step `wallthickness:<mm>` |
| Project file | Four optional fields with the pass's wall: `range_mm`, `given_mm`, `between_mm`, `sideways_mm`. Format unchanged; numbers no wall can have are ignored. A wall saved before has no range: it opens as a guess, "wall thickness not checked", until it is aligned again |

## 4. How good the range is

Synthetic pairs with scan noise and smooth shape error:

| | Faces only (656) | With side walls (270) |
| --- | --- | --- |
| True thickness inside the range | 97.0 % | 98.5 % |
| Called decided | 28 % | 76 % |
| ... of these, truth inside | 95 % | 99 % |
| ... error, 90 % below / worst | 0.48 / 1.06 mm | 0.18 / 0.66 mm |

The constants were chosen on these same pairs, so the first line is a fit, not an independent check. The review made
its own: 250 other even sheets (nine shapes, walls 0.9-7.8 mm), truth inside 249 times, and all 45 decided ones right to
0.36 mm. On its sheets fewer were decided: 9 % with the faces only, 49 % with side walls.

**Thinner flanks.** A drawn or thermoformed part is thinner where it is steep, and the two faces cannot tell that from a
wall of another thickness. From the review, thickness = wall x (1 - s x (1 - cos slope)), walls 1.5-5 mm:

| s | Sheets | Decided | Of these, truth inside | Thickness error, median / worst | Largest pose error |
| --- | --- | --- | --- | --- | --- |
| 0 (even) | 60 | 8 | 8 | 0.05 / 0.21 mm | 0.45 mm |
| 0.15 | 106 | 18 | 18 | 0.28 / 0.65 mm | 0.96 mm |
| 0.3 | 114 | 21 | 14 | 0.54 / 1.35 mm | 1.38 mm |

A wider range for all would make the even ones a guess as well, so the range stays and its tooltip names the assumption.

A typed thickness is accepted when it lies in the range (0.3 mm slack): true ones 97.5 % of the time, ones that are
4 mm wrong 32 % (47 % on the review's sheets, and 62 % of those 3 mm wrong). On a gentle bend a wrong reading therefore
passes: **the app cannot check the caliper there**. Two Sides, where
a rough number is typed, is stricter: at most half the way to the end of the range (true ones 82 %, 4 mm wrong 5 %).
The other true ones are placed as given and shown as a guess.

The reading works on coarse clouds too: with one point of 3 and of 7 kept, value and range stay within 0.2 mm.

**Along the wall.** With the true thickness held, how far does the pass lie from its place? `WallPair::sideways` works it
out from the same patches: a shape error of the size they scatter by moves the pass farthest along the ways the faces
hardly hold it, and 2 mm is taken where only the outlines do. Synthetic sheets of nine shapes, shape error 0-0.07 mm:

| | Used to set the 2 mm (160) | Other sheets (100) |
| --- | --- | --- |
| Pass lies closer than told | 154 | 94 |
| More than 0.7 mm off | 28 | 15 |
| ... of these, told to be that uncertain | 28 | 15 |
| Within 0.7 mm, but told to be uncertain | 79 of 132 | 47 of 85 |
| Verdict Good though more than 0.7 mm off | 12 | 7 |

It is a warning, not a measurement: more than half of the good ones get it too. Where a part turns on itself (a cylinder, a
ball) the worst were 5.6-5.8 mm off with 2 mm told. It does not change the verdict. On real parts: 0.5-0.8 mm told on
the private part, where 3.0 mm typed gave 0.04-0.11 mm from the reference; 0.55 mm told for the Revo shell, S2 to S1, which lies
0.66 mm from its marker fit.

## 5. The private part

Three passes: A one face, B and C the other. Reference: poses found with other evidence, wall 3.0 ± 0.2 mm.

| | Before | Now, nothing typed | Now, 3.7 mm typed |
| --- | --- | --- | --- |
| Wall, A onto B / B onto A | 2.75 / 4.30 mm | 1.66 / 1.67 mm | 3.69 / 3.71 mm |
| Wall, A onto C / C onto A | 1.04 / 4.60 mm | 1.55 / 1.54 mm | 3.71 / 3.71 mm |
| Range | none | 0.8-6.6 / 0.8-6.4 mm | the same |
| There and back, B / C | 1.67 / 3.82 mm | 0.00 / 0.01 mm | 0.00 / 0.00 mm |
| From the reference, B (both ways) | 0.44 / 1.42 mm | 1.38 / 1.38 mm | 0.79 / 0.79 mm |
| From the reference, C (both ways) | 2.17 / 1.69 mm | 1.55 / 1.56 mm | 0.75 / 0.75 mm |
| Align All: wall, B / C | 2.75 / 1.04 mm | 1.61 / 1.62 mm | 3.69 / 3.71 mm |
| Align All: from the reference, B / C | 2.10 / 2.18 mm | 1.46 / 1.47 mm | 0.82 / 0.75 mm |
| Shown as | Good | a guess, "wall thickness open" | Good |

- The review measured the walls in its own way, as the median gap between the faces: 1.43-1.56 mm with nothing typed and
  3.55-3.56 mm with 3.7 typed, so 0.10-0.16 mm less than the table says.
- "Shown as" follows from the library's result (`ThroughWall::settled`) and the app's tests with such results; the app
  itself was not run on these scans.
- With nothing typed the pose is **not reliably better** than before: one of the four was nearer by luck. What
  changed is that it is the same from every direction and is no longer called Good.
- 3.7 mm is itself about 0.7 mm off the reference's 3.0, and that is the whole of the 0.75-0.82 mm that is left. With
  3.0 mm typed the poses were 0.04-0.11 mm from the reference (measured on the thickness fit alone, not with Align).
- The scans accept both 3.0 and 3.7 mm: which one is right only the caliper can say.

## 6. What stays the same

One program prints every number of an ordinary placement (ordinary search with all candidates, hand fits, Align All
edges, Refine), built from the base and from this branch and compared byte for byte:

| Set | Result |
| --- | --- |
| Synthetic cover, two overlapping passes of a sheet | identical |
| `revo-scraper-v1`, all pairs, Align All | identical |
| `revo-shell-v1`, whole scenes, all pairs, Align All | identical |

The first comparison found a fault of this branch. S2 and S3 with their tables, which the base leaves Poor, came out
Good through a 5.4 mm wall: the two tables back to back. Flat faces fit anywhere and at any thickness. A wall that was found
from one start, in one direction and with an open thickness is now not offered (`ThroughWall::confirmed`);
`real_data_wall` has the case.

The app's tests found a second one. On a cloud thinned to a third of its points nothing was read, and Two Sides took 6.4 mm for a
3.7 mm wall as confirmed. The reading now follows the cloud's own spacing, and a wall nothing could be read about is a guess
there.

Repeated on the code after the review, it found a third one, made by the review fixes: a fit by hand of two cover scans that share a third of
their surface and show both sides of the wall was read as a wall, and with 5 mm given for the 3 mm wall it went 2 mm off. Now a
fit is only read as a wall when the shared surface alone would not hold the pass
(`a_fit_by_hand_on_shared_surface_reads_no_wall`).

The Revo shell's own wall is found as before: S2 to S1 through 2.87 mm (about 2.84 measured), range 2.3-3.8 mm, settled, 1.11 deg /
2.65 mm from the verified transform and 0.10 deg / 0.66 mm from the marker fit (the two references are 1.15 deg / 2.41 mm apart).

## 7. Tests

| | Result |
| --- | --- |
| `scancraft-align`, all | 189 passed, 0 failed, 29 ignored (real data) |
| `real_data`, `real_data_wall` with `revo-shell-v1` | 4 and 2 passed |
| `manual_place` with `revo-shell-v1` | 3 passed |
| App, `--bin scancraft -- --skip discovery` | 739 passed, 0 failed, 31 ignored |

New: `tests/wall_thickness.rs` (15), 9 unit tests, one real-scan test, 8 app tests. New tests for a gentle bend as a guess, a decided shape, both
directions, a given thickness, Align All with one thickness and with ways that disagree, and the field, saving and
reopening; six in the library and five in the app came with the review (section 9).

## 8. Open

- The card and the inspector were tested by their text only; nobody has looked at them in the window.
- The range's constants come from the synthetic pairs it was scored on, and assume a wall that is even to 2.5 %.
- Thinner flanks (section 4) make a sure thickness wrong, and nothing in the scans shows it. Only the tooltip says so.
- The place along a smooth sheet stays 1-2 mm open, more on a cylinder or a ball. The card tells it; the verdict can still be Good.
- The wall search on a dome depends on the frame of the scan: the same dome turned in its own frame came out turned over
  (Uncertain or Poor, "both ways" not agreeing) in 8 of 8 tries, and right in the 2 with its first frame. Found while
  writing a test; not compared with the base.
- In a project saved before, a pass that hangs on another pass's wall is not marked on opening (which pass it hangs on is
  not saved); the pass with the wall is.
- Move / Turn with the fit off says nothing about a wall, so the thickness given before is forgotten there.
- Settling one placement takes 3-5 s on a loaded PC.

## 9. Review

Nine findings. Each was checked in the code first, and all nine hold as described. The tests for findings 1 to 4, 8 (`known_mm`)
and 9 were run with their fix switched off, and fail. Not run that way: the Point Pairs test, the tooltip and line tests, the
broken numbers in a project file, and the test for the place along the wall (these texts and numbers did not exist before).

| # | Finding | What was done | Test |
| --- | --- | --- | --- |
| 1 high | Align All called a typed thickness Good that the scans exclude (3.7 mm tray, 6.5 typed): the joined range was stretched to the typed value | The range is only what the scans read; a given thickness never widens it. Now 3.4-4.5 mm, "the scans do not fit the thickness you gave" | `align_all_tells_that_the_scans_exclude_a_typed_thickness`, `a_typed_thickness_is_no_reading_of_the_wall` |
| 2 high | A wall saved by an older version opened as Good | Opens as a guess, "wall thickness not checked"; Refine All keeps it | `a_through_wall_placement_round_trips...` (extended) |
| 3 high | Move / Turn with its fit dropped the given thickness and ended Good at another one | Fits by hand and Point Pairs read the wall and hold the given thickness | `a_fit_by_hand_through_a_wall_keeps_the_measured_thickness`, `a_fit_by_hand_keeps_the_measured_wall_thickness`, `point_pairs_through_a_wall...` |
| 4 medium | Align Pass did not hand the doubt on | A pass that no sure pass holds inherits it, in Align Pass, Two Sides, fits by hand and Point Pairs | `a_pass_aligned_onto_a_guessed_wall_is_a_guess_too` |
| 5 medium | Thinner flanks make a sure thickness wrong | Not solved, told: the tooltips and section 4 name the assumption | `the_tooltip_names_what_the_thickness_rests_on` |
| 6 medium | Right thickness, wrong place, and nothing says so | The place along the wall is worked out and shown from 0.7 mm on (section 4). The verdict stays | `how_far_a_pass_may_lie_along_the_wall_is_told`, `a_place_the_faces_hardly_hold_is_told` |
| 7 low | A range typed in Two Sides was told as found by the shape | The tooltip says "You gave ..." | `the_tooltip_names...` |
| 8 low | Broken numbers in a project file or in `known_mm` were taken as they are | Ignored | `a_through_wall_placement_round_trips...`, `a_known_thickness_is_searched_too...` |
| 9 low | Nothing noticed when `align_all` did not call `agree_on_walls` | New test, run with the call removed: fails | `align_all_finds_one_thickness_for_one_wall` |

Two parts of the low findings are left as they are:

- *A typed thickness brings the wall between two tables back (S2 and S3 with their tables).* It says that there is a wall,
  so one is offered: ambiguous and not settled, a guess.
- *A Two Sides range that excludes the true thickness is settled (library, 4.6-5.6 mm for a 3.7 mm wall).* The range is the
  user's word and the scans are only asked within it. The app calls it a guess when the result sits at the end of the range or
  the scans fit another thickness better.
