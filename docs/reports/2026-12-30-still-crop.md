# On the turntable, what stands still is left out when the platter gives no depth, 30 December 2026

The real turntable is black and seen at a flat angle: no plane is found, nothing is cropped, and what stands behind and
beside it is fused at every pose of the part. Now a turntable pass without a found region leaves that out by itself.
Only what is **fused, shown and saved** changes; tracking is the same to the last digit.

**In short:** on the simulator the background goes from 84 to about 20 % of the cloud (Hybrid HD) and from 94 to about 12 % (Full-field HD, where the tracker held) at 0.5 and
1 degree a frame, and not one point of the part is taken, in the simulator or in 168 passes of made-up parts. It
needs most of a whole turn that is tracked. It was not tried on a real recording.

## 1. How it works (`crates/scancraft-slam/src/still.rs`)

1. **Axis** from the poses by least squares. No constant speed is assumed.
2. The last 40 degrees of turn are sorted into **cells** round the axis (5 mm x 5 mm x 5 degrees, in front of the scanner), again every 20
   degrees. A cell that held a point in 80 % of that turn, where a turning thing would have moved 30 mm, is *steady*. That is
   not yet *still*: the wall of a round part looks the same.
3. A steady cell is still
   - by **proof**: three other frames look through the place where its surface would be had it turned with the part, or
   - from the **outside**, after a whole turn: it stands 10 mm further out than all that was ever seen turning, and is no piece
     of a round thing. Its surface does not face the axis, or it lies unevenly to both sides of it although the other side is
     in open view.
4. The nearest still cell less 5 mm limits the part at its height and 10 mm above and below. What was seen turning or passing in front of the axis pushes the limit
   out again, and so does the doubt about the axis.
5. Fused points beyond the limit are **hidden, not deleted**. What was fused before the limit was known goes out once, when it is.
   Stored frames keep all their points, so undo, Continue Pass, saving and switching it off work on the full data.
6. A scanner that is moved starts a new "stand" with its own axis and limit.

In the app: a check box "Leave out what stands still" under the turntable's Motion (on), and one quiet line, "Turntable · What stands
still around the part is left out", in place of the warning that no table was found. Each frame range is saved with the project, and each
session's record says whether the rule was on. Recordings and projects without that entry replay and open as they were made; Track Again
uses the setting of today.

The prototype's third condition ("its ring never held a point on the side facing the scanner") was **not** taken over: on the made-up scenes it
took a whole black mug that is white inside, since only the back wall of such a mug is ever seen.

## 2. Before and after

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

## 3. It costs no part surface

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

## 4. Cost

On an idle machine of 8 cores, one pass at a time, 0.5 to 1.2 ms per *stored* frame for the rule itself (at 0.5 degrees a frame only every second frame is stored: 0.6
ms per frame). Rebuilding a whole pass with and without the rule, everything counted: 0.3 to 0.9 ms more per frame. It runs
on the fusion thread, not in tracking.

## 5. Left open and not tested

- **No real recording was used**, and no scanner. The numbers of the real case (98 % background) must be checked there first.
- Two still things at the same distance left and right of the axis look like a ring, and stay.
- Less than about 340 degrees of tracked turn: only what is proven goes. In the simulator that is roughly half of it.
- When a region is found late, the frames before it keep the rule and the frames after it do not have it.
- After 255 stands (a scanner that never rests) points are always shown.
- The published recordings were not replayed with the rule.
- `still::tests` takes about 3 minutes on 8 cores.
