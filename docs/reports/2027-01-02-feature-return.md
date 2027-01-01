# Feature return by recorded pictures

## Good enough (copy into the report and commit before the first number)

1. `turn1`: at least half of the pictures after the loss that show a known side with the part in range are placed. None is off by more than 3 degrees or 15 mm by the stickers.
2. F2, F3, F75, XF, XFs with the gaps: more placed than on the base or the same, none wrong, and the first picture after each gap within 3 degrees and 15 mm.
3. The same five and `turn1` up to its loss, without gaps: every pose, state and keyframe as on the base.
4. All Color passes (`turn2`, C2, C3, C60, XC, XCs, the five dark ones) exactly as on the base.
5. At most 1 ms more per picture at the median while tracking; the median lost picture under 120 ms at a quiet laptop (the base: 75 to 115 ms loaded).
6. The simulator suites of Color, Feature, picture return, notice and recovery stay green without changed limits. New tests: a printed part comes back in Feature, a plain round one stays lost, a pass without pictures is unchanged.

Choose thresholds on `turn1` and XF; run the others once at the end. Do not move a limit until a pass gets through. If one is not met, say which.


## 1. Picture search alone

Release replay at 3208e662. I asked the existing search separately after registration, before adding the current view. I measured corners independently from the RGB frame and registration depth on stored frames. The search saw the current poses of kept frames only. Its proposals never went into the tracker. These are raw answers, before the surface check or confirmation. No axis or turn rate went into the search.

The turn1 pose, state, keyframe and timestamp fields matched the supplied base on all 2,647 rows. All 1,719 pictures from 43.750 s were queried. The 186 prefix keys gave 172 usable views. A known side is within 4° of a prefix key by the stickers. The scorer compares each answer to that key corrected by the measured relative turn. I kept all 774 known sides as the conservative denominator, including 63 held as too near.

| turn1 | Asked | Found | Right | Wrong | No neighbourhood | Too little motion | Too few pairs | Fit refused |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Known, supplied score | 774 | 543 | 531 | 12 | 99 | 1 | 86 | 45 |
| Other | 945 | 0 | 0 | 0 | 945 | 0 | 0 | 0 |

All 12 errors occurred between 124.519 and 125.038 s. The last sticker sample is 125.183 s after the **first camera picture**, 124.144 s after the first processed depth frame. Interpolation holds that last angle for the remaining 18 pictures. For an independent check I matched the centres of three moving platter stickers in each of those 18 pictures to the closest three-centre pattern on the first turn. Across the 54 centres the median difference was 0.31 px, maximum 0.67 px. Using the sticker reference at those paired first-turn times gives 543 right and zero wrong. The official score above is unchanged. Even counting only its 531 right proposals clears the 258 threshold for part 2.

### Dark Feature recordings

One replay per gap size. Each omits three blocks beginning at 12%, 40% and 68% of the original processed sequence, rounded down. Every retained picture from the first gap onward was queried, even if shape had already recovered. The recorded settings leave the old joint tracker off here. The separate search can use later views from frames placed by shape. The lost column counts only pictures the base did not place. The independent replay of XF with 60 omitted matched the uninstrumented base on all logged poses, states, keyframes and timestamps.

| Pass | Gap | Asked | Base lost | Found | Right | Wrong | Under two views | No neighbourhood | No history | Too little motion | Pairs or fit |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| F2 | 60 | 982 | 3 | 0 | 0 | 0 | 805 | 45 | 0 | 132 | 0 |
| F2 | 200 | 562 | 562 | 0 | 0 | 0 | 562 | 0 | 0 | 0 | 0 |
| F3 | 60 | 733 | 235 | 0 | 0 | 0 | 0 | 369 | 0 | 364 | 0 |
| F3 | 200 | 313 | 169 | 0 | 0 | 0 | 0 | 183 | 0 | 130 | 0 |
| F75 | 60 | 886 | 3 | 0 | 0 | 0 | 454 | 393 | 0 | 39 | 0 |
| F75 | 200 | 466 | 466 | 0 | 0 | 0 | 466 | 0 | 0 | 0 | 0 |
| XF | 60 | 1011 | 4 | 0 | 0 | 0 | 33 | 774 | 1 | 203 | 0 |
| XF | 200 | 591 | 356 | 0 | 0 | 0 | 591 | 0 | 0 | 0 | 0 |
| XFs | 60 | 1294 | 3 | 0 | 0 | 0 | 0 | 246 | 3 | 1045 | 0 |
| XFs | 200 | 874 | 732 | 0 | 0 | 0 | 0 | 0 | 3 | 871 | 0 |

No picture proposal reached the pose fit on these ten runs. Some had almost no measured corners on the part. Even with up to 318 usable views on F3, there was no unique close group or too little moving detail. The supplied sticker scorer has no individual reference files for these five recordings. Zero answers means zero errors to score for the picture search alone. It says nothing about errors in shape recovery.

## 2. Scoring rules fixed before comparing returns

1. Freeze a platter reference per dark Feature recording. Use the sister recording’s sticker axis and rate. Fit the final ±1% of the rate once on the ungapped base, save it and use the same calibration for every version and gap. These quantities are for scoring only. No fitted axis, angle or rate enters the tracker, a test or a threshold.
2. Check the ungapped base against the steady turn and report its drift. Also compare poses at matching device timestamps.
3. Keep 3° and 15 mm. For F75, XF and XFs require agreement with both the platter and the ungapped base. For F2 and F3 compare motion from the stored frame at the same side to the measured return, using the platter step between their times. Also check the step from the last placed picture before each gap to the first placement after it. Give disagreement with the ungapped base separately for these two. Use the nearest previously stored side by wrapped platter angle, excluding the current frame. When testing a return use keys from before the interruption.
4. Score the same gaps on the base. No newly returned picture may be wrong and total wrong placements may not exceed the base. Count literal first pictures separately from the first accepted returns.
5. Keep the supplied sticker poses for turn1, including the scoring limitation at the end. Apply the same 3° and 15 mm limits.
