# More print on turntable passes in Color

## Acceptance rule frozen before measurement

Baseline = `anchor,edge,joint,shape-fallback,shape-until-led,return-confirm` on the same commit.

1. The five Color recordings without a dark stretch: none loses a picture; the 95 % position error against the stickers falls by at least 15 % in the mean of the five and grows by more than 0.2 mm on none. Now: C2 2.34, C3 2.07, C60 0.61, XC 1.97,
   XCs 1.60 mm.
2. The 5 % lowest number of matches behind the pose is at least 1.5 times today's on four of the five.
3. With `find-again` too, your three dark patterns on C2, C3, C60, XC, XCs, the controller also with the shape rule off: no placed picture more than 3 degrees or 5 mm further from the stickers than the same picture in the run without a dark stretch.
   How many of the 24 losses come back in time (15 pictures, 9 before) is reported, not a condition.
4. Time: `color_ms` plus `proc_ms` grow by at most 6 ms per picture (95 %) against the baseline measured in the same hour, one replay at a time.
5. Tests in the simulator: more matches and no worse pose on the vase; no wrong place on the part with repeating print (your scene); one test that a handheld pass finds the same features as before.

If it cannot be reached, say how far it gets and why. Do not change the rule after a number is known. Recordings where every number is better by chance do not exist: also report the medians and the largest errors.

## First probe

The rule was committed in 8715f711 before the probe. On the find-again base with recovery off, the only change was the turntable Color detector's maximum. Each cell below gives the fifth percentile and median of `joint_colour_support` over all processed pictures, including the first. The 1,200 column comes from the earlier uninterrupted baseline. All ten higher-budget replays lost zero pictures.

| Pass | 1,200 | 2,400 | 4,800 |
|---|---:|---:|---:|
| C2 | 35 / 56 | 65 / 93 | 88 / 162 |
| C3 | 33 / 56 | 60 / 90 | 80 / 161 |
| C60 | 34 / 46.5 | 56 / 78 | 76 / 95.5 |
| XC | 18 / 29 | 36 / 57 | 61.4 / 83 |
| XCs | 23 / 36 | 47 / 66 | 73 / 93 |

Both budgets cleared the 30% median improvement on all five. At 2,400 the smallest median improvement was 61% (C3, rounded). Changing the number of corners alone also raised the low end above 1.5 times baseline on all five. These are matches supporting a fitted pose. The stickers independently measure pose accuracy.
