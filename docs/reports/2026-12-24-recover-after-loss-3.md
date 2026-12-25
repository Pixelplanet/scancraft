# Finding the place again after a loss, part 3 (24 December 2026)

Branch `agent/tracking-recovery-3`, not merged. It replaces the trial of [23 December](2026-12-23-recover-after-loss.md). Feature
passes only: Color, Marker, Global Marker and the laser modes keep their old rules. No scanner was used and the app window was not opened.

"Before" is `dev` without any of this work. All numbers of the finished code come from one build (commit `dea2be0c`), except where a
line says otherwise.

**Reviewed and changed on 25 December.** The finished code and its numbers are in [Review](#review-25-december-2026). The sections before it describe the code
before the review, and some of their statements are corrected there.

## Result

- **On the two handheld recordings of the targets no frame is wrong any more, and fewer are lost.** One Feature, one Color, five gap lengths:
  2,926 right / 152 wrong / 1,743 lost frames before, 3,844 / 0 / 779 now. The Feature recording was used for tuning.
- **On the turntable the first frame after a gap is right 51 times of 60, before 21 times.** No frame is wrong *only* because of a wrong
  return, but on the round part some returns are wrong (see Review). Drift on the round smooth part stays: it alone makes 6,643 of the 7,415 wrong frames (before 9,754 wrong).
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

## Question for the owner (answered by the review)

The turn check takes the platter's speed from before the loss, only to refuse. If the platter is stopped or reversed during a loss, the
pass can stay lost for up to about a turn. Without the check a part with two like sides comes back on the wrong one. It is in for now.

After the review a stopped or reversed platter comes back within a few frames in the tests if the pass has seen every side of the part. If not, it can still stay lost. The check stays.

## Review (25 December 2026)

Two independent reviews read the code, repeated the replays, and tried new gap places and made-up scenes. The numbers above were confirmed. The
reviews also found places where the pass never came back, and returns to a wrong place. This section describes the code after the fixes. All its numbers come from
one build of commit `5423a863`; "reviewed" is the code of the sections above.

### In short

- **By hand** nothing is wrong on the usual recordings, as before the fixes, and no return is wrong at new gap places.
- **On the unseen handheld passes 34 long returns are right and 3 wrong** (`dev` 10 and 19). Fewer frames are lost than in the reviewed code (5,690, before 6,258) and
  more are right (3,170, before 2,655), but 60 more are wrong. Without gaps, one of these passes has 105 wrong frames more than `dev`.
- **The round part on the platter still comes back in wrong places at times:** 4 of 14 long returns at new gap places, before the fixes 7 of 14, on `dev` 17 of 17.
- **The cases that kept a pass lost for good are fixed**, except a piece of 30 mm or more put down during a pause.

| Target | Asked | Reviewed | Now | Met |
|---|---:|---:|---:|---|
| Handheld, right / wrong / lost frames | ≥ 3,600 / ≤ 10 / ≤ 950 | 3,844 / 0 / 779 | 3,844 / 0 / 779 | yes |
| Feature turntable, lost frames | ≤ 1,350 | 1,083 | 1,069 | yes |
| Feature turntable, right steps of 60 | ≥ 50 | 51 | 47 | **no** |
| Turntable frames wrong only because of a return | 0 | 0 | 1 | **no** |
| Unseen passes, returns right / wrong / far wrong | ≥ 30 / ≤ 3 / ≤ 1 | 30 / 2 / 1 | 34 / 3 / 1 | yes |
| The same, lost / far-off frames | ≤ 5,900 / ≤ 200 | 6,258 / 303 | 5,690 / 314 | lost yes, **far off no** |
| Color with the switch on, by hand: wrong / lost | 0 / ≤ 255 | 0 / 222 | 0 / 222 | yes |

Five right steps are gone and one is new, all on the round part. In four of the five the pass had drifted, and the return moved it towards the
truth (in the largest from 15.0° to 3.4° off). A step that repairs an older error does not count as right.

### What was found, and what became of it

| Finding | Now |
|---|---|
| A flat part (relief up to 4 mm) never comes back after more than a second | Fixed. Relief of 2 to 8 mm is back on the second or third frame, within 0.2 mm: after a pause, a loss while moving on, and 40 mm away |
| A piece added or taken away during a pause keeps the pass lost | Fixed for pieces taken away (up to 45 mm wide, back on the second or third frame) and for pieces put down up to 20 mm wide (at 20 mm on the tenth frame). **A piece of 30 mm or more put down keeps the pass lost** while the scanner is held there |
| A platter stopped during a pause: lost for good | Fixed. Back on the second to fifth frame in 24 cases (started again, left standing, turned back, half as fast), none wrong. The app tells the tracker when a capture was paused. In the simulator a platter turned back by 60° in a pause stays lost in 3 of 4 cases; `dev` goes on in the wrong place in all 4 |
| Continue Pass on a part with two like sides: half a turn wrong | Fixed. All 38 cases stay lost as "ambiguous" |
| Turntable, lost again right after a return: half a turn wrong | Fixed. All 10 cases stay lost |
| Fewer than one frame a second: a place is never confirmed | Fixed up to 1.5 s between frames, the slowest tried |
| 26 of 43 rules that no `scancraft-slam` test notices | Four are left, see "Open" |
| Time of Continue Pass missing in this report | See "Time" |
| Round part comes back in wrong places | Fewer, not gone |
| Unseen pass 2 without gaps goes 17° off in ordinary tracking | **Open.** A rule against it was tried and taken out |
| This report says too little about wrong returns | See "Corrections" |

### Three rules that did not survive

The first version of the fixes was worse by hand than the reviewed code. The simulator, a gap layout and an unseen pass showed it:

- **Trying places next to a fit** helps on the platter, where a round part hardly resists a turn. By hand it took the best of many fits beside a
  *wrong* place, and that one passed: one recording came back 58° off. Now it is for the platter only.
- **More contradiction allowed near the last pose**, for things put down, let a simulated part come back half a turn off in 3 of 5 runs. By hand it now
  holds only if the frame fits as well as the frames before the loss.
- **Taking stored surface back after a rough frame** was meant for unseen pass 2. It took unseen pass 3 12° off, which the reviewed code places right, and brought
  nothing on the turntable recordings. It is gone.

The first two have a test each that fails without the rule.

### Recordings

Right / wrong / lost frames. Returns are the first frames after more than a second without tracking: right / repaired an older error / wrong, in brackets more than
10° or 40 mm off. The reviewers chose the new gap places after the code was written. Two of these inputs are no independent proof any more, because they decided which rules were cut back: one
handheld gap layout (the 58° return) and unseen pass 3.

| Recordings | `dev` | Reviewed | Now | Returns `dev` | Reviewed | Now |
|---|---:|---:|---:|---:|---:|---:|
| Handheld Feature, usual gaps (used for tuning) | 1,693 / 152 / 1,289 | 2,611 / 0 / 325 | 2,611 / 0 / 325 | 1 / 3 / 0 (0) | 13 / 3 / 0 (0) | 13 / 3 / 0 (0) |
| The same, new gap places (4 replays) | 658 / 136 / 1,169 | 1,103 / 0 / 747 | 1,103 / 0 / 747 | 1 / 0 / 3 (2) | 13 / 0 / 0 (0) | 13 / 0 / 0 (0) |
| Handheld Color pass as Feature (6) | 936 / 172 / 458 | 1,101 / 0 / 451 | 1,101 / 0 / 451 | 5 / 2 / 3 (3) | 10 / 0 / 0 (0) | 10 / 0 / 0 (0) |
| Third handheld pass, one long loss (1) | 2,170 / 0 / 0 | 2,170 / 0 / 0 | 2,170 / 0 / 0 | 1 / 0 / 0 (0) | 1 / 0 / 0 (0) | 1 / 0 / 0 (0) |
| Unseen handheld passes (13) | 2,386 / 1,424 / 6,502 | 2,655 / 1,387 / 6,258 | 3,170 / 1,447 / 5,690 | 10 / 1 / 19 (12) | 30 / 2 / 2 (1) | 34 / 5 / 3 (1) |
| Feature turntable, usual gaps (25) | 20,423 / 9,754 / 1,513 | 23,192 / 7,415 / 1,083 | 23,551 / 7,070 / 1,069 | 8 / 0 / 20 (13) | 24 / 0 / 2 (0) | 23 / 0 / 3 (1) |
| Parts with sides, new gap places (7) | 4,278 / 1,702 / 2,359 | 7,044 / 0 / 1,295 | 7,042 / 0 / 1,297 | 4 / 0 / 12 (6) | 15 / 0 / 0 (0) | 15 / 0 / 0 (0) |
| Round part, new gap places (6) | 1,333 / 4,199 / 51 | 2,129 / 2,475 / 979 | 2,628 / 2,091 / 864 | 0 / 0 / 17 (15) | 6 / 1 / 7 (4) | 5 / 5 / 4 (1) |
| Color turntable passes as Feature (5) | 1,322 / 1,882 / 1,368 | 1,668 / 1,455 / 1,449 | 1,811 / 1,337 / 1,424 | 2 / 2 / 7 (4) | 6 / 1 / 0 (0) | 6 / 1 / 0 (0) |

- **Handheld:** in 24 of the 29 replays every pose is that of the reviewed code. The other five (unseen passes 2 and 4) part from it at a view that it refused as "flat" without a search. So the
  gain and the loss there come from the rule for low relief.
- **Unseen pass 2 without gaps** has two wrong returns, the reviewed code one. The larger one adds 17° after 1.7 s, on a pass that was already 15° off; it is such a flat view. The other
  is 6° off after 6.8 s.
- **Turntable:** the parts with sides have no wrong frame and no wrong return. The wrong frames are on the round part, or drift on the Color passes. The one far return at the usual gaps is the 18° step
  that repaired most of an older error and ended 3.4° off.
- **Color, switch off:** 32 of 32 replays give the rows of `dev` except times and one running point count. 30 of them are from the build before the last change, which does
  not reach Color (read); two were repeated with the final build.

### Simulator

17 cases with missing frames, seeds 16 to 20, and long gaps on seeds 16 and 17. The poses are the same as those of the reviewed code in 84 of 85 runs, frame by frame, and
the long gaps give the same counts.

| Right within 1° and 5 mm | `dev` | Reviewed | Now |
|---|---:|---:|---:|
| By hand, wrong / lost frames of 5,087 | 1,373 / 52 | 0 / 52 | 0 / 52 |
| Not by hand, wrong / lost frames | 872 / 2,562 | 566 / 2,470 | 586 / 2,450 |
| Long gaps by hand, right / wrong / lost | 1,218 / 280 / 113 | 1,549 / 0 / 62 | 1,549 / 0 / 62 |
| Long gaps by hand, returns right / wrong | 4 / 7 | 11 / 0 | 11 / 0 |
| Long gaps not by hand, right / wrong / lost | 915 / 188 / 355 | 998 / 45 / 415 | 998 / 45 / 415 |

### Every case worse than `dev` or than the reviewed code

More wrong or more lost frames in one of the two. "Layout" means one of the reviewers' gap layouts.

| Pass | Gap | `dev` | Reviewed | Now | Worse than |
|---|---:|---:|---:|---:|---|
| Round part, 4°/s | 20 | 317 / 943 / 0 | 594 / 664 / 2 | 596 / 662 / 2 | `dev` |
| Round part, 4°/s | 60 | 214 / 926 / 0 | 531 / 606 / 3 | 570 / 567 / 3 | `dev` |
| Round part, 12°/s | 0 | 218 / 819 / 0 | 158 / 879 / 0 | 158 / 879 / 0 | `dev` |
| Round part, 12°/s | 1 | 218 / 816 / 0 | 157 / 877 / 0 | 157 / 877 / 0 | `dev` |
| Round part, 12°/s | 5 | 186 / 836 / 0 | 158 / 864 / 0 | 158 / 864 / 0 | `dev` |
| Round part, 12°/s | 20 | 172 / 805 / 0 | 153 / 821 / 3 | 419 / 555 / 3 | `dev` |
| Round part, 12°/s | 60 | 166 / 691 / 0 | 306 / 310 / 241 | 350 / 272 / 235 | `dev` |
| Part with sides, 4°/s | 20 | 984 / 167 / 0 | 1,148 / 0 / 3 | 1,148 / 0 / 3 | `dev` |
| Part with sides, 4°/s | 60 | 195 / 617 / 219 | 479 / 0 / 552 | 479 / 0 / 552 | `dev` |
| Second part, 4°/s | 20 | 1,615 / 0 / 0 | 1,612 / 0 / 3 | 1,612 / 0 / 3 | `dev` |
| Handheld Color pass as Feature | layout S1 | 107 / 99 / 59 | 198 / 0 / 67 | 198 / 0 / 67 | `dev` |
| Handheld Color pass as Feature | layout S2 | 140 / 54 / 10 | 142 / 0 / 62 | 142 / 0 / 62 | `dev` |
| Round part, 12°/s | layout L1 | 126 / 716 / 50 | 358 / 388 / 146 | 496 / 282 / 114 | `dev` |
| Round part, 12°/s | layout L2 | 199 / 608 / 0 | 367 / 436 / 4 | 373 / 422 / 12 | `dev`, reviewed |
| Round part, 12°/s | layout L3 | 207 / 604 / 1 | 226 / 509 / 77 | 225 / 558 / 29 | `dev`, reviewed |
| Round part, 12°/s | layout L4 | 210 / 597 / 0 | 391 / 266 / 150 | 534 / 166 / 107 | `dev` |
| Round part, 4°/s | layout L1 | 334 / 841 / 0 | 359 / 814 / 2 | 510 / 663 / 2 | `dev` |
| Round part, 4°/s | layout L2 | 257 / 833 / 0 | 428 / 62 / 600 | 490 / 0 / 600 | `dev` |
| Part with sides, 4°/s | layout L1 | 326 / 583 / 157 | 1,064 / 0 / 2 | 1,054 / 0 / 12 | reviewed |
| Part with sides, 4°/s | layout L2 | 440 / 463 / 78 | 441 / 0 / 540 | 441 / 0 / 540 | `dev` |
| Second part, 4°/s | layout L2 | 778 / 3 / 664 | 781 / 0 / 664 | 780 / 0 / 665 | `dev`, reviewed |
| Color turntable pass 1 as Feature | layout L1 | 208 / 434 / 105 | 226 / 4 / 517 | 226 / 4 / 517 | `dev` |
| Color turntable pass 1 as Feature | layout L2 | 163 / 486 / 13 | 187 / 110 / 365 | 297 / 0 / 365 | `dev` |
| Color turntable pass 3 as Feature | layout L1 | 463 / 0 / 690 | 464 / 687 / 2 | 464 / 687 / 2 | `dev` |
| Unseen 1 | 0 | 207 / 308 / 290 | 71 / 446 / 288 | 71 / 446 / 288 | `dev` |
| Unseen 1 | 20 | 133 / 339 / 273 | 45 / 418 / 282 | 45 / 418 / 282 | `dev` |
| Unseen 1 | 60 | 103 / 48 / 474 | 48 / 184 / 393 | 48 / 184 / 393 | `dev` |
| Unseen 2 | 0 | 275 / 231 / 768 | 212 / 286 / 776 | 458 / 336 / 480 | `dev`, reviewed |
| Unseen 2 | 20 | 205 / 131 / 878 | 283 / 2 / 929 | 478 / 12 / 724 | reviewed |
| Unseen 2 | 60 | 199 / 163 / 732 | 208 / 2 / 884 | 287 / 2 / 805 | `dev` |
| Unseen 3 | 60 | 84 / 0 / 424 | 107 / 1 / 400 | 107 / 1 / 400 | `dev` |
| Unseen 4 | 20 | 297 / 24 / 502 | 468 / 3 / 345 | 469 / 4 / 344 | reviewed |
| Unseen 4 | 60 | 285 / 107 / 314 | 452 / 4 / 244 | 446 / 3 / 257 | reviewed |
| Unseen Color | 0 | 106 / 13 / 208 | 92 / 24 / 211 | 92 / 24 / 211 | `dev` |

In the simulator one run is worse than the reviewed code: a part held in the hand and moved fast (seed 18) is placed 17° off after six missing frames. That gives 27 wrong frames instead
of 7 (`dev` 40), and for this case over all seeds 451 / 93 / 370. The other cases in the older simulator table above are unchanged.

In the made-up scenes of the review, the first frame after something was put down or taken away is right. If the scanner then moves on across that spot, ordinary tracking puts 2 to 9 of the next 60 frames
more than 3° or 15 mm off, on `dev` 0 to 8. The reviewed code stayed lost in some of these cases.

Most of the other turntable rows are lost instead of wrong. The round part at 12°/s drifts from the start, also without gaps. Unseen passes 1 and 2 are explained above and below.

### Corrections to the sections above

- "No frame is wrong only because of a wrong return" is true for that count, but it hides wrong returns on a pass that has already drifted. In
  the 25 usual turntable replays 2 of 42 returns of the reviewed code were more than 3° off, now it is 3 of 42.
- **Unseen Color pass:** after its loss the *marker truth* is about 20° off, not the return. A reviewer checked it in the colour images. Corrected, `dev` has 96 / 23 / 208 and
  this code 108 / 8 / 211. The tables use the uncorrected truth.
- **Unseen pass 1** drifts more mostly because its error lies at the 3° limit in every version. With 5° and 20 mm the wrong frames are 194 on `dev` and 146 in the
  reviewed code, whose poses are the same as now.
- **"Lost for up to about a turn"** (question at the end) was wrong: a platter started again at the same speed was lost for good.
- The log now says "turn" when the turn check refused a place. Before, it said "residual" or "no_fit".

### Time

One made-up scene, one thread, three runs, on a busy PC. The older columns are the reviewer's, on another day, so only the ratio to an ordinary frame counts:

| Median ms (times an ordinary frame) | `dev` | Reviewed | Now |
|---|---:|---:|---:|
| Ordinary frame | 36–51 | 38–66 | 28–30 |
| Lost frame | 160–184 (about 3.5) | 300–389 (about 7.5) | 214–227 (about 7.5) |
| Continue Pass, looking for its place | 901–1,157 (about 20) | 1,817–2,000 (about 45) | 466–482 (about 16) |

The ratios compare the middle of the three runs. The work per ordinary frame was not counted again.

### Tests

On commit `5423a863`, with `-- --skip discovery`:

| Crate | Result |
|---|---|
| `scancraft-slam` | 169 passed, 1 ignored |
| `scancraft-pipeline` | 161 passed, 23 ignored |
| `scancraft-color` | 16 passed |
| `scancraft-core` | 9 passed |

The app's tests were not run with this code yet.

### Open

- **Fast frames by hand.** Three frames that turn 3 to 6° each put unseen pass 2 about 15° off, in ordinary tracking and before any long loss. `dev` stays below 4°. A
  reviewer's lead: with `dev`'s plain fit in ordinary tracking this pass has 9 wrong frames instead of 286 and pass 1 has 119 instead of 446, but pass 3 has 27 instead of 13. Not proven.
- **Like sides by hand.** If two sides differ by less than the noise, or only by a small boss of 6 to 8 mm, a return can take the wrong one. Seen in made-up scenes, with every version.
- **The round part on the platter** drifts and still comes back in wrong places at times. Shape does not tell there; it needs colour.
- **A piece of 30 mm or more put down during a pause** keeps the pass lost while it is in view.
- **Rules without a test:** that a flat view is refused before the search, and three about choosing a place in Continue Pass.
- No live scan and no look at the window.

## Review fixes (25 December 2026, afternoon)

A third review read the code above, merged with the other work of the day, and reported eight faults, four of them serious. All eight were
confirmed on the reviewed commit (`da107cbd`), six with tests that fail there, the slow frames by timing them, and four rules had no test. The seven faults in the code are fixed; three of the four rules have a test now that fails without them. Three could put a pass in a wrong
place. After a pause, on a pass with more than 64 stored views, the side that looks like the last one was found on one frame and forgotten on the next, and
the last side was confirmed 180° off. Continue Pass took the step between two sessions for a turn of the platter (165° in three seconds), so a wrong
rate judged the next returns. When the clock went back during a loss, places from before it stayed in question. And one stopped the scan: when no point moves, the pose became NaN, and the search tree panics on that. Two more of the same kind turned up during the
work. After a pause of twelve seconds the platter may have come to the opposite side by itself, and that side was found and ignored. And a part turned by hand during a pause of
less than three seconds was measured as the platter's speed (52 instead of 10 degrees a second). Now every place that fits after a pause is looked at again on every frame and stands against the
others until it is clearly weaker for three frames, nothing is taken before all stored views were tried, and what happened during a pause does not count for the speed. The other
faults only cost returns: a part turned by hand in a short pause stayed lost for some seconds, and Track Again was never told of a pause and stayed lost after it.

**Recordings.** 37 replays were repeated (the handheld Feature pass, the Color pass as Feature, the third handheld pass, the 13 unseen ones and the round part at both speeds with the usual gaps, and two parts with sides with 60 missing frames):
every pose, state, keyframe and point count is that of the code before, so are the right, wrong and lost frames in the tables above. Five of the 37 ran on the build before the last change, which acts only after a pause. The other turntable replays, the gap layouts of the usual handheld pass and the simulator were not repeated. None of these recordings contains a pause or a second session, so they show that nothing else changed, not that the new rules
for a pause are right. For those there are only made-up scenes: six shapes, three lengths of the pass before the pause, four pauses and five turns by hand, 360 cases. Right / wrong / lost are 111 / 8 / 241, before
85 / 8 / 267. 27 cases that were lost come back and one is lost instead of right (its two sides differ by 0.05 mm, less than the noise). **The 8 wrong ones are the same as before and still open:** only 130° of the part were scanned, its two
sides are alike within the noise, and it was turned by 180° by hand in the pause. The other side was never seen, so its shape cannot tell.

**Time.** Most of a lost frame went into starts that were tried one after another. They run in parallel now, and no pose changes by it. Made-up scenes on a quiet laptop with 12 cores, median / 95th
percentile of the lost frames in ms:

| | `dev` | Before | Now |
|---|---:|---:|---:|
| By hand, lost, unknown surface | 71 / 414 | 152 / 168 | 46 / 54 |
| By hand, Continue Pass looks for its place | 418 / 501 | 116 / 123 | 117 / 123 |
| Turntable, every side known, two alike | back 180° wrong at once | 328 / 405 | 164 / 230 |
| The same after a pause | back 180° wrong at once | 386 / 475 | 169 / 210 |
| Turntable, Continue Pass, two sides alike | 0 / 0 (most frames not searched) | 118 / 131 | 95 / 105 |

The worst single frame there takes 302 ms (before 640), on a part whose sides are all known and not alike, just after a pause. On the recordings, two replays side by side, the 95th percentile of a
lost frame is 140 ms on the usual handheld pass and 97 ms on the unseen ones (before 265 and 147, `dev` 768 and 403), the worst 257 ms (before 444, `dev` 6,060). Ordinary frames take as long as before.

**Tests.** On this code `scancraft-slam` has 179 passed and 1 ignored, `scancraft-pipeline` 187 passed and 24 ignored, and the two new replay tests of the app pass; its whole test program was not run again. **Still unproven:** on a turntable, more contradiction is allowed at the
last pose also when the frame fits a little worse than usual. In 231 made-up scenes with something put beside a stopped part it changed nothing. Two lines of the new code can be
switched off without a failing test: that known places are judged again on every frame, and that like sides are compared on the same frame.

## Check of the review fixes (25 December 2026, evening)

An independent check of the fixes above (`da107cbd..bcd49f48`) found no crash, no endless loop and the same poses with 1, 4 and 16 threads. Two faults of medium weight, both in the new test for a
device clock that goes back, are fixed with tests that fail without the fix:

- **Full-field HD with markers over USB** places the depth of a frame when the next one is there, and the step back to its time was taken for a new clock on almost every frame. The platter's rate and the last
  pose were forgotten each time. Such a frame now has its own call (`Tracker::set_waiting_frame_context`). No wrong pose was seen from it: the markers give the poses of this mode.
- **A clock that goes back into the time of a loss** also dropped the last pose and the platter's rate. On a turntable with a part whose sides look alike the next frame then took the first side that fitted, up to 180° wrong, where the
  code before had stayed lost. Now only the places found by the old clock are forgotten.

Left open (low) at the time: the rule that no place is taken before every group of stored views was tried has no test of its own.

**Follow-up (2026-12-25, agent pool `agent/j-20261225-164818-9f3a`).** The missing test now exists: `a_carried_place_waits_for_every_group_of_stored_views` in `crates/scancraft-slam/src/return_tests.rs` builds a turntable pass whose carried place reaches the frames it needs while `screened < search.groups` still holds, and asserts the return waits for the remaining groups. Checked by mutation: with `let untried = false;` in `recovery.rs::choose_return` the test fails (the carried place is returned on the first paused frame); with the rule intact it passes. `recovery.rs` itself is unchanged — the fix is the test.
