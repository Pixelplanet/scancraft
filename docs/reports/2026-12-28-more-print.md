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
