# Check Pass order and colour matching

## Frozen criteria

**Good enough (copy into the report and commit before the first number):** (1) C3, XC, XCs, all eight seeds: the full Check Pass is at most 5 % worse at median and 95 % than the drift check alone, and no picture is more than 1 mm worse than live.
(2) Passes left alone by the drift check alone are not worse after the full Check Pass (0.05 mm at the median, 0.1 mm at 95 %). (3) Every order is reported, also the losing ones. (4) At most 60 s for 1 000 stored frames on this laptop, or say what costs the time.
Do not move a limit until a pass gets through. If one is not met, say which.

## Part 2: which patch lines the pictures up better

You found that the earlier 11 x 11 centre-weighted patch gives 0.33 / 0.54 mm on `HH_PRINT` where today's 13 x 13 uniform one gives 0.65 / 0.89, and that `HH_PRINT` misses its factor of two because of that. So one test is red. Measure both (and at most two more, for example 13 x 13
weighted) in closure's two callers on C3, XC, XCs with seeds 0, 11, 29, 53, then the winner once on 7, 17, 41, 71. Change it only if it is better or equal on every recording at the 95 % error (5 % slack) **and** turns the test green. Otherwise say so and propose
what the test should ask instead; do not edit its limit. Live tracking uses the same helper: leave live tracking as it is unless you can show the same gain there with the live scoring you used before.
