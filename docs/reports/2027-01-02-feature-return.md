# Feature return by recorded pictures

## Good enough (copy into the report and commit before the first number)

1. `turn1`: at least half of the pictures after the loss that show a known side with the part in range are placed. None is off by more than 3 degrees or 15 mm by the stickers.
2. F2, F3, F75, XF, XFs with the gaps: more placed than on the base or the same, none wrong, and the first picture after each gap within 3 degrees and 15 mm.
3. The same five and `turn1` up to its loss, without gaps: every pose, state and keyframe as on the base.
4. All Color passes (`turn2`, C2, C3, C60, XC, XCs, the five dark ones) exactly as on the base.
5. At most 1 ms more per picture at the median while tracking; the median lost picture under 120 ms at a quiet laptop (the base: 75 to 115 ms loaded).
6. The simulator suites of Color, Feature, picture return, notice and recovery stay green without changed limits. New tests: a printed part comes back in Feature, a plain round one stays lost, a pass without pictures is unchanged.

Choose thresholds on `turn1` and XF; run the others once at the end. Do not move a limit until a pass gets through. If one is not met, say which.

