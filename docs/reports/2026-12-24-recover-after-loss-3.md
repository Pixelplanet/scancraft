# Finding the place again after a loss, part 3 (24 December 2026)

Branch `agent/tracking-recovery-3`, not merged. It replaces the trial of [23 December](2026-12-23-recover-after-loss.md). Feature
passes only: Color, Marker, Global Marker and the laser modes keep their old rules. No scanner was used and the app window was not opened.

"Before" is `dev` without any of this work. All numbers of the finished code come from one build (commit `dea2be0c`), except where a
line says otherwise.

## Result

- **On the two handheld recordings of the targets no frame is wrong any more, and fewer are lost.** One Feature, one Color, five gap lengths:
  2,926 right / 152 wrong / 1,743 lost frames before, 3,844 / 0 / 779 now. The Feature recording was used for tuning.
- **On the turntable the first frame after a gap is right 51 times of 60, before 21 times.** No frame is wrong only because of a wrong
  return. Drift on the round smooth part stays: it alone makes 6,643 of the 7,415 wrong frames (before 9,754 wrong).
- **On handheld passes not used for tuning the gain is smaller, and two targets are missed.** The returns are as good as asked (30 right,
  2 wrong, before 10 and 19). But 6,258 frames are lost (target 5,900) and 303 are far off (target 200). Both are better than `dev`
  and worse than the start of this round. 1,387 frames are wrong, nearly as many as before (1,424).
- **It is not free.** An ordinary Feature frame needs about 1.5 times the fitting work of `dev`. At the start of this round it was about 3 times.
- **It stays lost where shape cannot tell.** With gaps of 60 frames (about 3 s) one turntable pass is lost for 333 frames more than
  before, another for 241. Before, both went on in the wrong place, the first 90° off, the second more than 40°.

## Targets

Truth: marker dots seen by the camera, or the turning platter. A frame is right within 3° and 15 mm, a step across a gap within 1° and
5 mm. Gap lengths are 0, 1, 5, 20 and 60 frames, three gaps per turntable pass.

| | Target | Before | Start of this round | Now | Met |
|---|---|---:|---:|---:|---|
| Handheld, right / wrong / lost frames | ≥ 3,600 / ≤ 10 / ≤ 950 | 2,926 / 152 / 1,743 | 3,696 / 6 / 911 | 3,844 / 0 / 779 | yes |
| Handheld returns after more than 1 s, right / wrong | at most 1 wrong | 12 / 0 | 17 / 1 | 20 / 0 | yes |
| Feature turntable, lost frames | ≤ 1,350 | 1,513 | 1,251 | 1,083 | yes |
| Feature turntable, right steps of 60 | ≥ 50 | 21 | 51 | 51 | yes |
| Turntable frames wrong only because of a return | 0 | 1,441 | 0 | 0 | yes |
| Color, Marker, laser as delivered | as `dev` | | | 30 of 30 Color replays: same rows and same cloud | yes, see below |
| Color with the switch on, by hand, gaps 0, 20, 60: wrong / lost | 0 / ≤ 255 | 0 / 255 | 0 / 241 | 0 / 222 | yes |
| Color turntable with the switch on, gap 60, three passes: right / wrong / lost | not worse than 872 / 1,222 / 610 | 428 / 1,501 / 775 | 872 / 1,222 / 610 | 936 / 1,192 / 576 | yes |
| Unseen handheld passes, returns right / wrong / far wrong | ≥ 30 / ≤ 3 / ≤ 1 | 10 / 19 / 12 | 30 / 3 / 1 | 30 / 2 / 1 | yes |
| The same, lost / far-off frames | ≤ 5,900 / ≤ 200 | 6,502 / 586 | 5,866 / 181 | 6,258 / 303 | **no** |
| Simulator, handheld, seeds 16–20: wrong / lost of 5,087 | 0 / ≤ 103 | 1,373 / 52 | not run | 0 / 52 | yes |
| Pause of 5 s, scanner held still | back on frame 2 | not tested | frame 2 | frame 2 (test) | yes |
| Ordinary frame, fitting work against `dev` (asked: ms on a quiet PC) | ≤ 1.5 times | 1 | about 3 | 1.45–1.59, all together 1.52 | turntable yes, by hand just missed; ms on a quiet PC not measured |

Color was replayed. Marker, Global Marker and laser were not: they do not reach the changed code (read), and their tests in
`scancraft-pipeline` pass.

The handheld frames are all inside the limits but not all by much: the worst Feature frames are 3.0° or 12.5 mm off, the median is
0.4° and 2.1 mm.

## The unseen passes

Four Full-field HD + Marker passes replayed as Feature with gaps of 0, 20 and 60 frames, and one Color pass: 13 replays, run once with
the finished code. Right / wrong / lost frames, in brackets those far off (more than 10° or 40 mm):

| Pass | Before | Start of this round | Now |
|---|---:|---:|---:|
| 1 | 443 / 695 / 1,037 (0) | 396 / 822 / 957 (3) | 164 / 1,048 / 963 (2) |
| 2 | 679 / 525 / 2,378 (513) | 861 / 551 / 2,170 (161) | 703 / 290 / 2,589 (284) |
| 3 | 284 / 39 / 1,501 (25) | 397 / 9 / 1,418 (0) | 388 / 14 / 1,422 (1) |
| 4 | 874 / 152 / 1,378 (43) | 1,227 / 49 / 1,127 (0) | 1,308 / 11 / 1,073 (0) |
| Color | 106 / 13 / 208 (5) | 103 / 30 / 194 (17) | 92 / 24 / 211 (16) |
| All | 2,386 / 1,424 / 6,502 (586) | 2,984 / 1,461 / 5,866 (181) | 2,655 / 1,387 / 6,258 (303) |

- **Both misses come from pass 2.** Without gaps, 284 frames are far off. An error of 17.5° starts in ordinary tracking, before the
  first long loss, and is the same at the start of this round. Probably a later return then fits the surface stored in the wrong place.
  With gaps of 20 frames this code has 2 wrong frames where the start of the round had 218, but it misses one return that gave about
  150 right frames.
- **Pass 1 drifts more** (1,048 wrong frames, before 695, at the start of this round 822). None of its returns is wrong. Which step
  made the drift larger was not measured.
- The cause is not clear from the code, so nothing was changed. These passes were not used for tuning, but pass 2 was looked at after
  the result. A next round needs other unseen passes.

## What each step brought

| Step | Change | Measured on the private passes |
|---|---|---|
| 1 | Starting point taken over and simplified; one residual limit (√2 times the pass's own) for handheld and turntable | Handheld Feature 2,463 right / 6 wrong / 457 lost, one wrong return |
| 2 | A rival place goes only when a frame contradicts it or it was clearly weaker for three frames. Places are recognised by motion per time | 2,480 / 5 / 449, but three wrong returns |
| 3 | The wait for 3 mm or 2° of movement is gone, on the turntable too: a second agreeing frame is enough. The frames set aside meanwhile are gone as well | 2,470 / 4 / 463, one wrong return; right turntable steps unchanged |
| 4 | Second start only when the first fit is poor or the interval uneven; coarse gates look at every second point (400 to 2,000); a frame that shows only a flat piece is not searched | see "Work" |
| 5 | App: the alert shows after 2 s without tracking. On flat surface it says "Tracking lost · aim at the object, not only the table". Places that wait for a second frame are reported on their own, so the turntable crop no longer takes the old pose for the found one | tests only |
| 6 | Tests see a rendered depth image. They showed that several rough fits ending in one place were counted as rivals; they count once now | With steps 4 to 6: 2,611 / 0 / 325, no wrong return |
| after 6 | The turn check allows at most 75° | one return 91° off is gone, see next section |

Steps 1 to 3 were measured on the builds of their time. Step 2 alone had more wrong returns than step 1. It stayed because one missed
frame must not decide between two places (tested), and the finished code has no wrong return on this recording.

### A fault found in the final replays

The first final build brought one turntable pass back 91° off after 39 s. The turn check allowed half the platter's turn plus 15°,
which was 98° by then, more than from one side of a box to the next. The limit is now 75° at most. The pass stays lost there. All
numbers were made again with the new build. The limit was chosen on this pass, so it is no independent proof.

## Left out

- **Waiting for movement** and **frames set aside**: no measured use (step 3).
- **At most 500 points in the coarse gates**: least work, but the handheld pass drifted up to 3.5° and had 21 wrong frames.
- **"The two agreeing frames must follow each other directly"**: tried with the 75° limit, no difference on five passes.
- **A view that is flat to within 4 mm, the sides of a round smooth part, a side the pass has not seen**: shape cannot decide these.
  They need colour.

## Every case that got worse

Against `dev`, right / wrong / lost frames. Cases not listed are equal or better in wrong and lost frames.

| Private pass (Feature, turntable) | Gap | Before | Now | Why |
|---|---:|---:|---:|---|
| Round part, 12°/s | 0 | 218 / 819 / 0 | 158 / 879 / 0 | drift from the start |
| | 1 | 218 / 816 / 0 | 157 / 877 / 0 | drift |
| | 5 | 186 / 836 / 0 | 158 / 864 / 0 | drift |
| | 20 | 172 / 805 / 0 | 153 / 821 / 3 | drift |
| | 60 | 166 / 691 / 0 | 306 / 310 / 241 | one gap of three stays lost, before 43–48° off |
| Round part, 4°/s | 20 | 317 / 943 / 0 | 594 / 664 / 2 | second frame needed |
| | 60 | 214 / 926 / 0 | 531 / 606 / 3 | second frame needed |
| Part with sides, 4°/s | 20 | 984 / 167 / 0 | 1,148 / 0 / 3 | second frame needed |
| | 60 | 195 / 617 / 219 | 479 / 0 / 552 | two gaps of three stay lost, before 90° off |
| Second part, 4°/s | 20 | 1,615 / 0 / 0 | 1,612 / 0 / 3 | second frame needed |

Unseen handheld passes, numbered as above:

| Pass | Gap | Before | Now | Why |
|---|---:|---:|---:|---|
| 1 | 0 | 207 / 308 / 290 | 71 / 446 / 288 | drift |
| | 20 | 133 / 339 / 273 | 45 / 418 / 282 | drift |
| | 60 | 103 / 48 / 474 | 48 / 184 / 393 | drift |
| 2 | 0 | 275 / 231 / 768 | 212 / 286 / 776 | see above |
| | 20 | 205 / 131 / 878 | 283 / 2 / 929 | stays lost, before up to 82° off |
| | 60 | 199 / 163 / 732 | 208 / 2 / 884 | stays lost, before three wrong returns |
| 3 | 60 | 84 / 0 / 424 | 107 / 1 / 400 | one frame |
| Color | 0 | 106 / 13 / 208 | 92 / 24 / 211 | not looked into |

Private passes against the start of this round: 3 more lost frames in each of three turntable cases and 2 in one handheld case; the round part at 4°/s
has one right step less at gaps 20 and 60 (2 of 3 and 1 of 3), with 307 and 266 more frames right.

Simulator, seeds 16–20, those of the 12 cases not made by hand that lose more frames:

| Case | Before | Now |
|---|---:|---:|
| Turning in steps of 16° | 631 / 330 / 176 | 681 / 270 / 186 |
| Held in the hand, fast | 318 / 233 / 363 | 451 / 73 / 390 |
| Held in the hand | 458 / 70 / 396 | 480 / 46 / 398 |
| Uneven turning | 264 / 100 / 566 | 268 / 93 / 569 |
| Back at the same place | 664 / 0 / 0 | 659 / 0 / 5 |
| Back on the opposite side | 470 / 194 / 0 | 594 / 0 / 70 |

All turntable cases together: 2,630 / 872 / 2,562 before, 3,028 / 566 / 2,470 now.
**22 of 35 of these passes still end lost** (before 25). By hand a knock costs 42 lost frames instead of 37 and no wrong ones (before 612).

## Work

The PC was busy all night, so milliseconds say little. The table counts points times iterations of all fits per frame, in thousands.
It comes from the code before the 75° limit, which adds no fit.

Ordinary frames that both programs tracked:

| Private pass | Gap | Frames | `dev` | Now | Ratio | Fits per frame |
|---|---:|---:|---:|---:|---:|---:|
| Handheld Feature | 0 | 487 | 81 | 126 | 1.55 | 1.26 |
| | 60 | 173 | 60 | 96 | 1.59 | 1.21 |
| Turntable Feature | 0 | 1,211 | 29 | 44 | 1.49 | 1.18 |
| | 60 | 446 | 28 | 41 | 1.45 | 1.16 |

`dev` always makes one fit. Half of the frames need at most 1.27 times its work; the frames with a second fit make up the rest.

Lost frames, where the search runs:

| Private pass | Gap | `dev`: frames, median, worst | Now: frames, median, worst |
|---|---:|---:|---:|
| Handheld Feature | 0 | 209, 28, 1,738 | 33, 150, 338 |
| | 60 | 337, 86, 1,351 | 130, 133, 344 |
| Turntable Feature | 60 | 221, 32, 193 | 464, 225, 294 |

So the worst lost frame by hand costs a fifth to a quarter of before, but a usual lost frame costs more, on the turntable seven times.

Times, **taken under load**: three pairs of alternating single runs without gaps, median time of the whole frame, now against `dev`, on
the frames both tracked. Handheld 0.96, 0.82 and 0.36 (the PC was much busier during the third `dev` run), turntable 1.15, 1.14 and
0.99. The slowest lost frame by hand took 0.5–0.6 s, before 2.8–3.4 s. This does not replace a run on a quiet PC, which is still open.

## Tests

Run on the finished code, always with `-- --skip discovery`:

| Crate | Result |
|---|---|
| `scancraft-slam` | 138 passed, 1 ignored |
| `scancraft-color` | 16 passed |
| `scancraft-pipeline` | 158 passed, 23 ignored |
| `scancraft-core` | 9 passed |
| `scancraft` (app) | 703 passed, 30 ignored, 2 failed under load |

The two failures are time limits: Align All did not finish in 120 s, and a test of the live AI mask ran into its 20 s limit without
colour images. Both passed when repeated alone.

The new turntable test with two like sides fails when the turn check is taken out. The test with a stopped platter passes without it too,
so it guards the result, not the check.

## Limits

- Handheld truth comes from one Feature and one Color recording. The unseen passes are Marker passes replayed as Feature.
- The simulator has hardly any loss of more than a second.
- The alert and its wording were tested in code, not looked at in the window.
- No live scan was made with this code, and no timing on a quiet PC.

## Question for the owner

The turn check takes the platter's speed from before the loss, only to refuse. If the platter is stopped or reversed during a loss, the
pass can stay lost for up to about a turn. Without the check a part with two like sides comes back on the wrong one. It is in for now.
