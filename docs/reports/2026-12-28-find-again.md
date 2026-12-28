# Finding known print after loss

## Acceptance rule frozen before measurement

Third pattern chosen in advance, `300:24:300`.

1. The ten recordings without a dark stretch: every pose as before, to the last digit (they are never lost).
2. Dark stretches `150:60:400`, `150:6:250` and one more pattern of your choice, fixed in advance, on C2, C3, C60, XC, XCs, the controller with the shape rule off too:
   - no placed picture more than 3 degrees or 5 mm further from the stickers than the same picture in the run without a dark stretch;
   - back within 15 pictures from the moment the part again shows a side within 10 degrees of a stored view, in at least 8 of 10 losses.
3. While lost at most 50 ms per picture (95 %), on this laptop.
4. A test in the simulator for each: comes back after a dark stretch; does not come back wrongly on a part whose print repeats (build that scene); Pause and Resume.

If it cannot be reached, say how far it gets and why. Do not change the rule after a number is known.
