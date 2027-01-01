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

## 3. Integrated replays

### turn1

The base and branch match on all 928 rows before the scoring cut, including the 150 not placed. The first accepted return is at 102.029 s. There are 78 additional stored frames and no placements on unfamiliar sides. The largest error of any accepted return was 1.97° and 7.27 mm.

| Trial | Right | Wrong | Refused on known sides | Other sides placed |
|---|---:|---:|---:|---:|
| Base | 0 | 0 | 774 | 0 |
| Shape required on both checks and following frames | 222 | 0 | 552 | 0 |
| Also check retained free space on following frames, shipped on this branch | 316 | 0 | 458 | 0 |
| Also keep recent confirmations and allow local colour evidence on a new dropout | 357 | 9 | 408 | 0 |
| Extra confirmation history alone | 316 | 0 | 458 | 0 |

The nine failures were all beyond the final sticker measurement. All nine passed the independent three-sticker comparison. I kept the original score and left both experiments out. Keeping more confirmations gave no benefit on its own. No limits changed. The chosen return recovers 40.8% of all known sides and 44.4% of the 711 remaining after excluding explicit near holds. The latter is a proxy for range, since absence of a hold does not prove that the entire part was in range. Even on that denominator the target of 356 is missed by 40.

### Ungapped Feature controls

I used the supplied base executable with the same version 6 options as the branch for both gapped and ungapped comparisons. The base placed every ungapped picture. Error is the maximum step discrepancy from the first placed frame to each later one against the frozen platter reference, with mm measured on the object. The earlier estimates in the scoring note used a different run. The maximum discrepancies here are larger. A fitted steady turn is an evaluation proxy. The numbers cannot distinguish speed variation from tracker drift.

| Pass | Frozen °/s | Max ° | Max mm | Rows | Changed rows | Median tracked ms base / branch |
|---|---:|---:|---:|---:|---:|---:|
| F2 | 4.19934 | 18.03 | 20.37 | 1320 | 0 | 48.4 / 47.6 |
| F3 | 11.86494 | 51.61 | 57.51 | 1037 | 0 | 54.1 / 54.1 |
| F75 | 4.22983 | 3.42 | 5.60 | 1211 | 0 | 55.0 / 52.6 |
| XF | 11.96150 | 1.99 | 4.05 | 1353 | 0 | 53.7 / 54.7 |
| XFs | 4.17279 | 3.75 | 3.94 | 1675 | 0 | 48.4 / 48.5 |

F2, F3 and F75 reached the lower bound of the allowed rate fit. I checked the earlier local ungapped replays of these three. Their logged states, poses and keyframes were identical to the new base. I did not refit the reference on any gapped or candidate run.

### Feature gaps

Counts start at the first gap, excluding omitted pictures. Both versions have exactly the same placements, poses, states, keyframes and paired timestamps on all 9,292 retained rows including the prefixes. The two wrong columns count failures under the frozen rules and the next column counts disagreements over either limit with the ungapped base. No new placement or new error came from the picture search.

| Pass | Gap | Placed each | Wrong base | Wrong branch | Outside ungapped limits | Pictures refused before first return in each interval |
|---|---:|---:|---:|---:|---:|---|
| F2 | 60 | 979 | 0 | 0 | 4 | 1, 1, 1 |
| F2 | 200 | 0 | 0 | 0 | 0 | all, all, all |
| F3 | 60 | 498 | 134 | 134 | 498 | all, 4, 1 |
| F3 | 200 | 144 | 19 | 19 | 144 | all, 1, 78 |
| F75 | 60 | 883 | 91 | 91 | 0 | 1, 1, 1 |
| F75 | 200 | 0 | 0 | 0 | 0 | all, all, all |
| XF | 60 | 1007 | 0 | 0 | 0 | 2, 1, 1 |
| XF | 200 | 235 | 0 | 0 | 0 | 176, all, 1 |
| XFs | 60 | 1291 | 126 | 126 | 0 | 1, 1, 1 |
| XFs | 200 | 142 | 142 | 142 | 0 | all, all, 194 |

All 30 literal first pictures were refused on both versions. Of the 19 intervals with a return, 15 first placements passed. Three failed on F3 (steps of 4.22° / 6.40 mm, 3.43° / 3.67 mm and 6.67° / 9.28 mm). One failed on XFs at 200 by the absolute platter comparison despite a step of 2.93° / 3.23 mm. The small displacement errors and larger angle errors can coexist because the step measures displacement on the object.

### Cost

Logged processing time on the same laptop, release, one replay at a time, eight cores. Over the 13,355 placed control pictures the median went from 51.5 to 50.8 ms. Ungapped alone it went from 51.7 to 51.2 ms. The pooled tracking limit passed. Individual runs varied, notably F3 with 60 omitted at 52.7 to 56.2 ms and 200 at 56.7 to 58.7 ms. Median lost cost was 49.9 ms on 2,533 control rows and 45.3 ms after the turn1 cut excluding near holds. The supplied turn1 base prefix was much slower (99.35 vs 44.6 ms tracked) and is unsuitable for inferring a speedup. An interrupted timing run was discarded and repeated in isolation.
