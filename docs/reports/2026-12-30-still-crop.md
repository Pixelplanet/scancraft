# On the turntable, what stands still is left out when the platter gives no depth, 30 December 2026

The real turntable is black and seen at a flat angle: no plane is found, nothing is cropped, and what stands behind and
beside it is fused at every pose of the part. Now a turntable pass without a found region leaves that out by itself.
Only what is **fused, shown and saved** changes; tracking is the same to the last digit.

**In short:** on seven of eight real recordings 94.7 to 100 % of what is far from the part goes in a pass of about 260 degrees or more (87 % in a badly tracked one), and not
one point of the part is taken (section 6). The first version (sections 2 to 4) needed a whole turn and could cut a part whose poses drifted; section 7 says what a review found and what
changed. Section 1 describes the rule as it is now.

## 1. How it works (`crates/scancraft-slam/src/still.rs`)

1. **Axis** from the poses by least squares. No constant speed is assumed.
2. Once a full 40-degree window fills at least 7 of its 8 five-degree bins, the frames of the last 40 degrees are sorted into **cells** round it
   (5 mm x 5 mm x 5 degrees, in front of the scanner), again every 20 degrees. A cell that held a point in 80 % of those bins, where a turning thing
   would have moved 30 mm, and whose mean normal turns by at most 8 degrees between the first and second half of the window is *steady*. That is
   not yet *still*: the wall of a round part looks the same.
3. Steady cells that lie together (one radius and height, 15 mm x 25 mm) are *still* when half of them have a normal that points along the turn by
   at least `max(0.2, 1.25 * 5 / (r * 0.44))` (~0.32 at 45 mm, ~0.24 at 60 mm, 0.2 from 71 mm on), or when their normals do not turn with the angle (a wall square to the axis), and when they do not go round the axis for 60 degrees or more in one
   piece. Something that turns and yet stays in a cell must be round about the axis there, so it has no such normals; the ribs of a round part have, but go round
   it. A cell counts only when it was steady in two stretches of 40 degrees that do not overlap in the part's angle (modulo 360 degrees) and whose mean normals agree within 20 degrees: poses that slip or a pass turning back and forth cannot confirm the same stretch twice.
4. The nearest still cell less 5 mm limits the part at its height and, where the part was not seen to come within 30 mm of it, 10 mm above and below.
   What was seen passing in front of the axis belongs to the part: it pushes the limit out again, and nothing still can stand nearer than that. So does the doubt about
   the axis. There is no limit before 240 degrees of turn.
5. Fused points beyond the limit are **hidden, not deleted**. What was fused before the limit was known goes out once, when it is; limits are handed to the live view only after `refresh()`, and consecutive limits between polls are combined with `StillLimit::and()` and applied before appending new points.
   Stored frames keep all their points, so undo, Continue Pass, saving and switching it off work on the full data.
6. A scanner that is moved by more than 8 mm across or along the axis, or tilted by more than 3 degrees, starts a new "stand" with its own axis and limit.

In the app: a check box "Leave out what stands still" under the turntable's Motion (on), and one quiet line, "Turntable · What stands
still around the part is left out", in place of the warning that no table was found. Each frame range is saved with the project, and each
session's record says whether the rule was on. Recordings and projects without that entry replay and open as they were made; Track Again
uses the setting of today.

## 2. Before and after (first version)

Simulator (`dark_platter`, `MOCK_STILL_THINGS`: board, bar, post, box and ledge), a whole turn, noise seeds 0-4. Share of the finished cloud
that is background, %. A vase off the centre is on the platter: the tracker loses the simulator's usual part beside still things.

| mode | degrees a frame | before, seeds 0-4 | after, seeds 0-4 | part points taken | pictures lost, all seeds |
| --- | --- | --- | --- | --- | --- |
| Full-field HD, Color | 0.5 | 93.2 / 94.6 / 94.7 / 94.8 / 93.4 | 90.8 / 10.5 / 10.2 / 14.0 / 91.1 | 0 | 431 |
| Full-field HD, Color | 1 | 94.5 / 94.6 / 94.5 / 94.5 / 93.1 | 12.1 / 11.6 / 13.3 / 12.7 / 90.3 | 0 | 104 |
| Full-field HD, Color | 4 | 61.4 / 61.3 / 61.3 / 61.7 / 61.5 | 16.0 / 1.3 / 1.4 / 1.3 / 9.4 | 0 | 0 |
| Hybrid HD, Color | 0.5 | 84.2 / 84.0 / 83.8 / 83.8 / 84.0 | 22.9 / 23.5 / 15.4 / 20.1 / 19.4 | 0 | 0 |
| Hybrid HD, Color | 1 | 84.0 / 83.9 / 84.2 / 84.0 / 83.6 | 15.1 / 15.8 / 24.1 / 20.5 / 15.1 | 0 | 0 |
| Hybrid HD, Color | 4 | 46.9 / 46.6 / 46.6 / 46.4 / 46.9 | 25.3 / 15.0 / 25.1 / 25.2 / 23.2 | 0 | 0 |
| Hybrid HD, Feature (seed 0 only) | 0.5 | 66.4 | 66.4 | 0 | 284 |
| Hybrid HD, Feature (seed 0 only) | 1 | 66.1 | 66.1 | 0 | 140 |
| Hybrid HD, Feature (seed 0 only) | 4 | 67.7 | 67.7 | 0 | 42 |
| Full-field HD, Feature (seed 0 only) | 0.5 | 75.9 | 75.9 | 0 | 596 |
| Full-field HD, Feature (seed 0 only) | 1 | 79.2 | 79.2 | 0 | 225 |
| Full-field HD, Feature (seed 0 only) | 4 | 82.1 | 82.1 | 0 | 74 |

- **Two Full-field HD rows with 90 %** (0.5 degrees, seeds 0 and 4; 1 degree, seed 4): the tracker lost the pass after part of the turn. The rule only
  has the proof then, and leaves the rest in.
- **What is left** is mostly the board or bar where it starts nearly straight behind the axis (it cannot be told from a round
  thing there), and at 4 degrees a frame cells that are seen too seldom.
- **Feature:** the simulated tracker follows the still things (turn error up to 180 degrees), with the rule and without. Then they are what
  "turns with the part" and the rule can do nothing. The part of the task about Feature is therefore only shown to do no harm.

The Feature rows were measured before the last two changes to the rule.

Reproduce: `cargo test --release -p scancraft-pipeline --test still_things -- --ignored --nocapture the_table` (`STILL_SEEDS`, `STILL_STEP`, `STILL_MODE`).

**With a found region** the pass stays as it is. The rule would have left out 0 points there: the region already leaves no background
in that scene.

## 3. It costs no part surface (first version; the same tests run now)

`still_tests.rs` measures depth on made-up parts (15: cylinders, cup, bowl, ring, off-centre parts, overhangs, a thin arm, a rod on the axis, a half shell, a black
mug and a black dish that are white inside, a light platter) with still things around them. Points of the part taken: **0 of 754 804, in 168 passes**.

| pass | surroundings gone, worst to best part, % |
| --- | --- |
| even turn | 93 - 100 |
| 2 degrees and 5 mm of drift over the turn | 93 - 100 |
| stop and go, uneven speed | 94 - 100 |
| turning back | 94 - 100 |
| stands still at first, frames lost | 93 - 100 |
| scanner moved, then held in the hand | 68 - 80 |
| projector sees other parts of a round inside | 98 - 100 |
| picture cut at one side | 100 |
| still things 8 mm beside the part | 84 - 100 |
| a block 3 to 5 mm under an overhang | 97 - 100 |
| 5 degrees and 13 mm of drift | 81 - 96 |
| two frames placed 27 mm off | 92 - 99 |

On the way these scenes caught real losses, all mended: the dish (a still board beside it was judged together with it), every part after one frame placed
wrong (the frames after it joined that frame's stand), and the dish again with strong drift (the second way of step 3 is off when the axis is that unsure).

**Each guard was switched off in turn**, and a test failed each time: proof, the look at roundness (each half and "in open view"), what passes in front, the
whole turn, the 10 mm, stands, doubt, the 5 mm, three proofs, three cells together, the wider margin for later frames. Two of them only fail with stronger drift than
asked for (three cells together, the wider margin). What was seen *turning* pushing the limit out had no test of its own and is now one
number with what passes. The limit on the drift and the choice of the stand fail their test too when taken back.
(Most of these runs were made before the last two changes, drift limit and choice of the stand; the ones about wrong poses after them.)

## 4. Cost (first version)

On an idle machine of 8 cores, one pass at a time, 0.5 to 1.2 ms per *stored* frame for the rule itself (at 0.5 degrees a frame only every second frame is stored: 0.6
ms per frame). Rebuilding a whole pass with and without the rule, everything counted: 0.3 to 0.9 ms more per frame. It runs
on the fusion thread, not in tracking.

## 5. Left open and not tested

- No live scan with the rule yet; the real recordings with section 8's fixes are in section 9.
- Less than 240 degrees of tracked turn: nothing goes.
- What is seen only in part of the turn, since the part hides it, and thin things in a pass with few stored frames (one every 4 degrees) often stay.
- What stands within about 30 mm of the reach of the part, or where something came and went in front of the axis, stays near that height.
- Once the scanner was moved within a pass, or the switch changed between two sessions, the live view keeps what it showed (and any pending limit is cleared); Stop shows the pass without it.
- When a region is found late, the frames before it keep the rule and the frames after it do not have it.
- After 255 stands (a scanner that never rests) points are always shown.
- The published recordings were not replayed with the rule.

## 6. Real recordings (same day, private; measured on commit `d05cc36e` before section 8)

Hybrid HD over USB, the black turntable, no platter found in any of them. "Part" is what lies within 105 mm of the turning axis: the part and the platter's
stickers. The first version was tried in a headless replay of whole passes, the rule as it is now on every stored frame of the same replays. Tracking is the same to the last digit
with and without the rule.

| recording | tracked turn, degrees | axis wanders, mm rms | first version: points before -> after | now, at the end: gone at 105-160 mm / beyond | the same at about 260 degrees | part points taken, both |
| --- | --- | --- | --- | --- | --- | --- |
| C2 | 316 | 0.4 | nothing | 99.1 / 99.9 % | the same | 0 |
| C60 | 256 | 0.4 | nothing | 99.3 / 96.2 % | the same | 0 |
| C3 | 718 | 0.6 | 1,896,442 -> 54,518 | 98.7 / 100 % | 73.0 / 82.4 % (282 degrees: 95.6 / 99.0 %) | 0 |
| XC | 897 | 1.8 | 1,745,502 -> 82,176 | 99.2 / 100 % | 98.5 / 100 % | 0 |
| XFs | 379 | 0.4 | 1,435,850 -> 77,507 | 98.8 / 100 % | 98.9 / 100 % | 0 |
| F75 | 321 | 1.1 | 2,351,577 -> 1,779,424 | 99.0 / 96.2 % | 99.0 / 97.0 % | 0 |
| turn2 | 259 | 1.0 | nothing | 75.8 / 94.7 % | the same | 0 |
| F3 | 661 | 12.6 | nothing | 0 / 86.7 % | 60.8 / 94.0 % | 0 |

Whole passes replayed with the rule as it is now. The poses are the same as without it, and nothing within 105 mm of the axis goes.

| recording | tracked turn, degrees | points before -> after |
| --- | --- | --- |
| C60 | 256 | 1,870,222 -> 94,854 |
| F2 | 298 | 1,385,630 -> 72,589 |
| C2 | 316 | 1,499,653 -> 51,745 |
| F75 | 321 | 2,351,577 -> 102,584 |
| XCs | 379 | 1,368,212 -> 78,616 |
| XFs | 379 | 1,435,850 -> 86,404 |
| C3 | 718 | 1,896,442 -> 60,742 |
| XF | 896 | 1,932,972 -> 94,070 |
| XC | 897 | 1,745,502 -> 88,998 |
| F3 (axis wanders 12.6 mm) | 661 | 2,261,247 -> 787,745 |
| turn2 (1,202 of 2,528 pictures tracked) | 259 | 151,440 -> 103,889 |
| turn1 (778 of 2,647 tracked) | - | 650,203, nothing goes |

- In turn2 what goes at 105 to 130 mm lies evenly round the axis over all of the turn: something that stood still, smeared by the turn.
- The first version did nearly nothing below 340 degrees (C2, C60, F75, turn2) and nothing with an axis that wanders by more than 3 mm (F2, F3).
- F3 is a badly tracked pass: the poses put the still things at many places between 105 and 160 mm, inside the limit with its doubt.

## 7. After the review (same day)

A review with its own made-up passes found that the first version could take part of the part:

| what | cause | now |
| --- | --- | --- |
| a dish, black outside and white inside, with one side in shadow lost 69 % | places that gave no depth counted as open view | that way of telling is gone |
| 22 - 31 % of a round part lost after more than one turn with 5 - 6 mm of drift a turn | a proof compared places on the part over several turns | no proof from poses any more; only the axis comes from them |
| 8 - 33 % lost when the poses slipped by 15 - 35 degrees for a while | the same | the same, and two stretches of turn are needed |
| 0.4 - 3 % of an arm lost over a low still thing | the still thing's limit reaches 10 mm up, and the arm was seen at too few angles or never in front | step 4: not where the part comes within 30 mm |
| a limit from before Undo was handed to the live view | not cleared | cleared |
| points did not come back into the live view when the limit widened | they counted as handed out | handed out again |
| 13 ms a frame after 3,000 frames | every open cell asked every view | gone: linear, 0.3 to 0.9 s for a whole pass of 400 to 800 stored frames |
| labels of Isolate Object were reused for a pass with the rule switched | the switch was not in their key | it is |

On the simulator (vase 30 mm off the axis, 400 degrees, 2 degrees a frame) the background goes from 46,100 to 5,100 points in Hybrid HD, Color and from 104,200 to 33,200 in
Full-field HD, Color, no point of the part with it. At 4 degrees a frame, which section 2 has too, it now does next to nothing there: the vase hides the board half of the time, and a narrow
picture seldom holds a cell twice. The proof from other frames and the comparison of both sides are **removed**. What decides now is only seen in front of the scanner: whether the
surface that stays at one place is round about the axis.

**Made-up passes** (`many_made_up_passes`): any number gives a pass with one of 36 parts (also pieces of dishes that are black outside, ribbed, oval, off-centre and
tilted ones, gears, blades), a room, wall, post, box or low block around it, 235 to 800 degrees of turn, a projector beside the camera, and poses that drift, wander or slip by 28 degrees.
1,000 passes (3000 to 3999): none loses a point of the part. Of what stands around the part 23 % go in passes of up to 260 degrees, 91 % up to 350 and 85 % above (many of them drift or slip).

Every safeguard was taken out once, on 200 random passes (2000 to 2199, before the two stretches and the flat walls came in). Passes that lose something of the part: "nothing still
nearer than the part was seen" 8 (up to 19.6 %), the doubt about the axis 3 (up to 0.5 %), the normals 1 (0.1 %), none for the others alone. On passes made for them: "not where the part comes within 30 mm" 6 of
23 with a blade or arm (up to 1.7 %), normals and ribs together up to 90 %, the part's reach together with either of its neighbours 6 to 20 %, and one stretch instead of two 1.6 % (an arm, 28 degrees
of slip). 26 of these passes are a test (`made_up_passes_lose_nothing_of_the_part`).

## 8. After the second review (same day)

A second review of commit `d05cc36e` with new made-up shapes, motions, live-view stress tests and 5,000-frame benchmarks found nine issues (three high, four medium, two low), plus one slip-window gap exposed by extending `many_made` to 1,000 passes:

| finding | before (`d05cc36e`) | now |
| --- | --- | --- |
| 1. Scanner raised or lowered along the axis (`Stand::fits` ignored axial offset) | all-white wide base under high shelf lost **54.6 %** in `judge` and **51.9 %** in full `Tracker` (stayed on stand 1) | `Stand::fits` checks `along.abs() < AXIS_MOVED_MM` (8 mm, same bound as across); **0 %** lost (`a_scanner_raised_or_lowered_along_the_axis_starts_a_new_stand`) |
| 2. Off-axis black cup (`ALONG_TURN = 0.2` too low for 25-deg 5-deg-bin span; `again` checked occupancy only; sub-40-deg steady inserts) | off-axis black mug (`r=60`, 12 mm off) lost **19.2 %** in `judge` / **17.4 %** in `Tracker`; all-outside-black cylinder (`r=52`, 12 mm off) lost **74.3 %** / **75.5 %** | radius-scaled `max(0.2, 1.25 * 5 / (r * 0.44))`, `again` requires mean normals within 20 deg, no `steady` before a full 40-deg window (`had_full` runs the first one right at 40 deg); **0 %** lost (`an_off_axis_black_cup_loses_nothing`) |
| 3. Turning flat face (`is_flat()` passed at 540 deg; back-and-forth confirmed the same 40-deg stretch via window end) | black D-cup lost **16.3 %** at 540 deg and **42.0 %** in `judge` / **33.4 %** in `Tracker` back-and-forth | `Steady` keeps its `(lo, hi)` interval and requires disjoint stretches modulo 360 deg; each window rejects cells whose first-half vs second-half mean normal turns > 8 deg (still things measured p99 < 1 deg, turning flat faces 16–24 deg); **0 %** lost across D-cup, double-D cup, and off-axis black square/hex cups over 2–3 turns and back-and-forth (`a_turning_flat_face_loses_nothing`) |
| 4. Unbounded `Stand::frames` while `axis` is `None` | 5,000 non-rotating frames grew to **5,000 frames / +1.18 GB RSS** | capped at 64 frames before `axis?` (`frames_stay_bounded_without_an_axis`) |
| 5. Live view under fusion bursts and coalesced limits | skipped `refresh()` published `L1` (90 points missing after widening); coalesced `L1 -> L2` duplicated **15,995** points | `Fusion` takes `new_limit` only after `refresh()`, stores points and limit under one lock, combines limits with `StillLimit::and()`, and retains pending points before appending (`live_view_matches_fused_after_burst_and_coalesced_limits`) |
| 6. `SurfaceModel::next_frame` dirty radius missed surfels after axis shift | probe surfel stuck hidden at `voxel_mm = 0.2` after axis shift + tilt | marks all coarse cells dirty on the rare limit updates (`a_shifted_axis_never_leaves_surfels_stuck_hidden`) |
| 7. Stale `Fusion::limit` after Stop -> Continue Pass (`leave_out_still = false`) | `take_still_limit()` returned session 1's limit during session 2 | cleared whenever `stands_mixed` becomes true and when a session ends or snapshots (`stale_limit_is_cleared_when_stands_mix`) |
| 8. `HashMap` order in `band.line` float sums | randomized SipHash order | `BTreeMap` for `Stand::steady` |
| 9. Retired stands kept 102.4 KB `came` buffers | **24.9 MB** across 255 stands | `Stand::retired` uses an empty `Vec` (`retired_stands_hold_no_buffers`) |
| Slip-bridged window (`seen = 3..4` bins during 28-deg slip in extended 1,000-pass run) | 2 of 1,000 extended passes (`50007`, `50883`: off-axis black hex cup + 28-deg slip) lost 15.9 % / 29.5 % | full window requires `seen >= 7` of 8 five-degree bins; **0 of 1,000** lose points |

**Measurements after all fixes:**

- **Simulator (`still_things`, vase 30 mm off-axis, 400 degrees, 2 degrees a frame):** Hybrid HD, Color background `46,029 -> 5,601` (before: `46,100 -> 5,100`), Full-field HD, Color `104,220 -> 31,246` (before: `104,200 -> 33,200`); 0 part points lost, tracking identical to the last digit.
- **Original random passes (`made_up`, `STILL_ORIG=1`):**
  - `20000..20500` (500 passes): **0 of 500** lose part points; surroundings gone **33 %** up to 260°, **92 %** up to 350°, **87 %** above (before `d05cc36e`: 33 % / 92 % / 88 %).
  - `40000..40500` (500 passes): **0 of 500** lose part points; surroundings gone **28 %** up to 260°, **90 %** up to 350°, **81 %** above.
- **Extended random passes (`made_up_extended`, `50000..51000`, 1,000 passes — adding 5–25 mm off-axis black-outside mugs/cylinders/dishes/square/hex cups, D and double-D cups, 25 % raised/lowered scanner, 25 % back-and-forth):** **0 of 1,000** lose part points; surroundings gone **21 %** up to 260°, **73 %** up to 350°, **79 %** above (lower average because a quarter of passes split the turn into two stands by raising/lowering the scanner).

## 9. Real recordings with the fixes of section 8 (2026-12-31)

The twelve private recordings again (whole passes, headless replay): poses identical in all twelve, no point within 105 mm of the axis gone
in any. Points left before and after section 8: C2 51,745 / 52,365, C3 60,742 / 60,930, C60 94,854 / 94,829, F2 72,589 / 128,114,
F75 102,584 / 120,787, F3 787,745 / 795,758, XC 88,998 / 89,006, XCs 78,616 / 78,640, XF 94,070 / 94,089, XFs 86,404 / 86,235, turn2
103,889 / 117,418, turn1 650,203 both (it never turned far enough). So the stricter proofs leave a little more of the surroundings in three
passes (F2: 95 instead of 99 % of what is beyond 130 mm goes) and cost nothing else.
