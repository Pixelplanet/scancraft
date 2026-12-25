# Finding the part after a gap, 23 December 2026

**Corrected on 24 December 2026** ([part 3](2026-12-24-recover-after-loss-3.md) has the finished work): totals added at the top, one Color
turntable pass is no miss, the handheld passes are now scored against marker dots, and one sentence about the checks was wrong. The build described here
was not merged in this form.

**Keep this branch under review.** It fixes the repeated wrong-side lock in the covered and knock tests. It still accepts some bad poses and can lose the rest of a handheld scan. The private recordings do not support enabling it as a general fix.

## All errors together

The first row of the table under "Targets" counts only errors that begin on the first frame after a gap. A pass can also go wrong a few
frames later. With everything counted, the 12 default Feature cases on seeds 6–10 (60 passes) give:

| | Before | After |
|---|---:|---:|
| Passes with at most 1 % wrong points, whatever the cause | 15 of 60 | 28 of 60 |
| Wrong points of all stored | 24.4 % | 4.4 % |
| Frames placed right / wrong / lost | 7,126 / 2,089 / 2,024 | 8,451 / 767 / 2,021 |
| Passes lost for good (at least the last 15 frames) | 18 | 18 |

Handheld recordings against marker dots, right within 3° and 15 mm of the truth, all five gap lengths together:

| | Before: right / wrong / lost frames | After |
|---|---:|---:|
| Feature | 1,693 / 152 / 1,289 | 1,210 / 163 / 1,770 |
| Color | 1,233 / 0 / 454 | 790 / 440 / 457 |

By hand this build was worse than the old one. After losses of more than a second it came back in the wrong place seven times on Color and once on Feature, the old one never.

## Targets

Noise seeds 6–10 were reserved for the final comparison. A stored frame is wrong above 1° or 5 mm. The split between a wrong return and drift is defined with the diagnostic table below.

| Measure | Before | After | Assessment |
|---|---|---|---|
| At most 1% wrong-return points per noisy default Feature case and seed | 33/60 | 52/60 | Miss. Worst 75.64% → 50.79% |
| Same limit on the five added cases | 13/25 | 22/25 | Miss. A pass can meet this by staying lost |
| First scripted return correct after cover or knock | 0/10 | 10/10 | All ten returned in one or two frame slots. Worst angle anywhere in those passes fell from 180° to 1.63° |
| Correct first return within 15 frame slots on cover, knock, same view, asymmetric bracket and stall | 5/25 | 22/25 | 88%, short of 90%. This counts two stalls already lost, excludes unseen and deliberately ambiguous views |
| Longest reported loss ≤15 frames anywhere in a noisy default Feature pass | 42/60 | 42/60 | No overall gain. There is no independent per-frame label of when a view becomes unambiguous |
| Unseen object never locked | 5/5 | 5/5 | Pass |
| Clean and handheld cases on seeds 1–3 | Reference | No flagged regression | Pass by the comparison tool, with additional single lost frames on fast handheld |
| Marker and Global Marker | Reference | Identical non-time trace fields and non-time benchmark metrics on all eight seeds | Cross and Single laser surface hashes also match. No blanket bitwise claim for unrecorded modes |
| Private returns within 1° and 5 mm of uninterrupted replay | 48/144 | 66/144 | Improved, with substantial errors remaining |
| Ten uninterrupted turntable recordings | Reference | Nine identical, C60 loses 124 more frames | Pass. The 124 frames that the old build kept are 91–92° wrong |

The same-view seed 6 first return was off by 2.13° and 9.48 mm. Four frames were stored outside tolerance before convergence. The opposite-side scene used to accept the wrong side immediately in every held-out run. Now it waits 18–19 slots. Seed 7 first returned 1.25° and 5.82 mm off, improving to 0.03° and 0.09 mm on the next frame. That first error counts. The largest remaining default wrong-return shares were on fast held seed 9 and stepped seed 10. Several passes also drifted badly without a new loss. The per-seed tables show both error types and the loss cost, including changes below the comparison tool's reporting threshold.

## Development findings

* All six scripted covered and knock returns on seeds 1–3 were wrong before and correct after. The new first returns took one to three input slots. Other gaps still caused errors, including 1.29% wrong-return points on covered seed 3.
* On the opposite side the old worst errors were 177.56°, 177.15° and 178.72°. The new ones were 0.83°, 0.68° and 1.04°. Waiting cost 18 lost frames per pass. The asymmetric bracket went from no return to a correct return one frame later on all three seeds.
* The held-scanner results illustrate a limitation of assigning causes by the first wrong frame. On seed 1 the old tracker had 36.1% wrong-return points. The new one had 35.04% drift points. The first accepted pose can pass the thresholds and the next few can slide. The combined error barely changed.
* On stall seed 1, frame 100 was already 1.02° and 5.58 mm off. The first tracked view after the stall was frame 104 at 0.18° and 0.93 mm. Seeds 2 and 3 had already lost the part before the scripted stall. Treating them as successful rejections would overstate recovery.
* The first candidate on all private gaps gave 68 returns within tolerance out of 144, compared with 48 before. It also disturbed regular tracking on the uninterrupted recordings. The final short-delay exception protects those passes at the expense of some short-gap gains.

## Release tests

The app binary passed 703 tests, SLAM 118, Color 16, core 9 and pipeline 157. Discovery was excluded. The identical-site stale return and moved-part Continue tests both failed on the old tracker. The former also checks a clear single site. The delay regression failed before the short-delay exception. The original turntable tests now resume fusion on frame 70, with the first return used only for tracking. The replay range and rigid half-step tests passed. No scanner, installer or live stream was used.

## Uninterrupted recordings

Nine of ten turntable passes had identical replay rows apart from timing and asynchronous totals, and byte-identical clouds. C60 changed after the first lost frame. It lost 174 → 298 of 892 rows. The median dot-based object error over accepted views fell from 7.38 to 6.89 mm and rotation RMS from 37.86° to 3.16°. Different subsets of frames contribute to those errors. The next four proposed fits had 87–89% support but 15.6–17.6% visibility conflict. I kept the visibility veto. This is no regression: measured against the platter, the 124 frames that the old build kept are 91–92° wrong.

Handheld Color lost 104 → 112 of 391. Handheld Feature lost 205 → 371 of 701. At the 3,111 ms stall the original replay lost one row and resumed. The revised tracker found no viable sampled fit and never resumed. At the 3,583 ms stall the old tracker lost the remainder and the new one was still lost. These are replay states. The table "All errors together" has the score against marker dots.

An offline experiment retried empty stale searches with the full gate sequence on the sample. The first fit at the earlier stall had 62% support but contradicted 4% of older free space. The eventual return after 29 rows differed from the uninterrupted original by 2.77° and 21.69 mm. Loss fell to 237 on Feature and 67 on Color, but the last Color pose differed by 38.62° and 149.72 mm. The experiment is excluded because there is no evidence that the extra locks are correct.

## Gaps in private recordings

Each cell gives counts in order **within tolerance / outside tolerance / still lost / missing uninterrupted reference**. Wait counts delivered rows before a return and excludes failures to return. The last columns measure the relative turn against dots where available. Rows HF and HC are handheld Feature and Color. **Agreement here is with the uninterrupted replay of the same build, which has drifted itself on five of the ten turntable passes. It is not accuracy.** The step across each gap measured against the platter is right (1°, 5 mm) in 50 of 120 cases before and 86 of 120 after. For the handheld rows use the table at the top.

The change gave 66 instead of 48 returns within tolerance out of 144. Wrong comparisons fell from 80 to 63. Non-returns went from 9 to 8, missing references stayed at 7. Single-frame totals were unchanged. At five frames the extra correct returns on XF and XC were offset by fewer on C3 and HF. At 20 frames the biggest gains were on F75, XF, XFs and XCs. At 60 frames HC lost both of its former correct returns. Direct dot comparisons over 1° fell from 30/59 to 18/59, but C2, C3 and C60 had larger worst errors. A 176.82° error on C3 is a serious remaining failure.

| Pass | Build | 1 | 5 | 20 | 60 | Median wait | Dot error median / worst ° | >1° |
|---|---|---|---|---|---|---|---|---|
| F2 | old | 2/1/0/0 | 1/2/0/0 | 0/3/0/0 | 0/3/0/0 | 0.0 | – | – |
| F2 | new | 2/1/0/0 | 1/2/0/0 | 1/2/0/0 | 1/2/0/0 | 0.0 | – | – |
| F3 | old | 2/1/0/0 | 0/3/0/0 | 0/3/0/0 | 0/3/0/0 | 0.0 | – | – |
| F3 | new | 2/1/0/0 | 0/3/0/0 | 0/3/0/0 | 0/3/0/0 | 0.5 | – | – |
| F75 | old | 3/0/0/0 | 3/0/0/0 | 0/3/0/0 | 0/3/0/0 | 0.0 | – | – |
| F75 | new | 3/0/0/0 | 3/0/0/0 | 3/0/0/0 | 1/2/0/0 | 0.5 | – | – |
| XF | old | 3/0/0/0 | 1/2/0/0 | 0/3/0/0 | 0/3/0/0 | 0.0 | – | – |
| XF | new | 3/0/0/0 | 3/0/0/0 | 3/0/0/0 | 1/2/0/0 | 0.5 | – | – |
| XFs | old | 3/0/0/0 | 3/0/0/0 | 0/3/0/0 | 0/2/1/0 | 0.0 | – | – |
| XFs | new | 3/0/0/0 | 3/0/0/0 | 3/0/0/0 | 2/1/0/0 | 0.5 | – | – |
| C2 | old | 1/2/0/0 | 0/3/0/0 | 0/3/0/0 | 0/3/0/0 | 0.0 | 0.61 / 16.88 | 5/12 |
| C2 | new | 1/2/0/0 | 0/3/0/0 | 0/3/0/0 | 0/2/1/0 | 0.0 | 0.84 / 139.80 | 5/11 |
| C3 | old | 2/1/0/0 | 1/2/0/0 | 0/3/0/0 | 0/3/0/0 | 0.0 | 3.49 / 57.59 | 7/12 |
| C3 | new | 2/1/0/0 | 0/3/0/0 | 1/2/0/0 | 0/3/0/0 | 0.5 | 0.60 / 176.82 | 4/12 |
| C60 | old | 1/1/0/1 | 1/1/0/1 | 0/2/0/1 | 0/2/0/1 | 0.0 | 0.76 / 40.97 | 4/12 |
| C60 | new | 1/1/0/1 | 1/1/0/1 | 0/2/0/1 | 0/2/0/1 | 0.5 | 0.86 / 86.82 | 4/12 |
| XC | old | 2/1/0/0 | 0/3/0/0 | 0/3/0/0 | 0/3/0/0 | 0.0 | 3.27 / 33.34 | 8/12 |
| XC | new | 2/1/0/0 | 1/2/0/0 | 1/2/0/0 | 0/3/0/0 | 0.5 | 0.54 / 15.52 | 4/12 |
| XCs | old | 3/0/0/0 | 3/0/0/0 | 0/3/0/0 | 0/2/1/0 | 0.0 | 1.08 / 147.75 | 6/11 |
| XCs | new | 3/0/0/0 | 3/0/0/0 | 3/0/0/0 | 1/2/0/0 | 0.5 | 0.24 / 1.59 | 1/12 |
| HC | old | 2/0/0/1 | 2/0/0/1 | 3/0/0/0 | 2/0/1/0 | 0.0 | – | – |
| HC | new | 2/0/0/1 | 2/1/0/0 | 3/0/0/0 | 0/2/0/1 | 1.0 | – | – |
| HF | old | 1/1/1/0 | 2/0/1/0 | 1/0/2/0 | 0/0/2/1 | 0.0 | – | – |
| HF | new | 1/1/1/0 | 0/1/2/0 | 0/1/2/0 | 0/0/2/1 | 0.0 | – | – |
| All | old | 25/8/1/2 | 17/16/1/2 | 4/29/2/1 | 2/27/5/2 | 0.0 | 1.01 / 147.75 | 30/59 |
| All | new | 25/8/1/2 | 17/16/2/1 | 18/15/2/1 | 6/24/3/3 | 0.0 | 0.56 / 176.82 | 18/59 |

## Time on the laptop

The release benchmark with a single job recorded the existing profiler span around the new search. On seed 1 across covered, knock, unseen and normal turntable, 92 searches ended lost. Median 14.34 ms and worst 97.80 ms meet the 60 and 200 ms limits in this sample. All 95 calls including successes had a 14.59 ms median. The maximum was on table-normal frame 47. The machine was about 97% idle at launch. This excludes building the plane target, other pipeline work and frames deliberately left out by the benchmark. The old code has no equivalent span. A 98 ms synchronous call can still block more than one live input period.

The serial benchmark used one loop. Cross and Single laser marker passes and VCSEL Feature produced identical surface hashes between builds. The handheld Hybrid recording includes losses and its surface changed.

| Serial step in ms | Old median | New median | Old max | New max |
|---|---:|---:|---:|---:|
| Cross Marker | 0.229 | 0.237 | 0.911 | 1.153 |
| Single Marker | 0.900 | 1.046 | 1.651 | 1.975 |
| VCSEL Feature | 3.061 | 2.508 | 5.396 | 6.283 |
| Handheld Hybrid | 23.900 | 27.391 | 2584.176 | 125.427 |

In the first recorded worker run on C3, 159 → 143 of 240 inputs were used with median 34.89 → 40.63 ms. These runs used the first eight logical processors. Independent benchmarks, tests and antivirus activity overlapped the timing window. Idle capacity was down to 27% by the end. The serial and worker comparisons cannot establish unchanged normal speed.

Three alternating repeats per build, spread over eight logical processors with six Rayon threads, gave 178/176/183 inputs for the original and 171/182/179 for the candidate. Their median counts were 178 and 179. Median frame times across the three runs were 42.65 and 40.83 ms. The machine was 44.5% busy before these repeats and 55–61% busy during them. This is a loaded comparison. It does not demonstrate the quiet-machine rate reported for the earlier speed work.

## What changed

The old search often never saw a good start. On covered seed 1 it proposed the other side at frame 133 and confirmed it at 134, 176.41° away. The accepted fit had 81.7% support, 0.440 mm residual and 2.4% visibility conflict. Starting the same registration from truth gave 82.8%, 0.267 mm and no conflict. On knock seed 1 the wrong lock at frame 230 had 81.1% support against 93.1% for the truth start. A support threshold alone accepts both. On the textured vase geometry can even favour the wrong answer.

The tracker now remembers up to eight accepted poses with device times. After three intervals, a delay greater than one and a half median intervals suggests a missing frame. For short delays within the existing quick-step window, ordinary registration continues when the extra predicted motion fits inside one keyframe angle and the first ICP gate. This exception ends when tracking fails or confirmation is pending. Until the history is ready the existing path applies.

The search starts at the last pose, short and longer estimates of the rigid step, any available prior and the tentative pose. A stale or lost view adds stored starts. Device time changes the starts only. Rotation and translation advance as one rigid motion, so a curved path stays curved. After a direct return, the next prediction uses one normal interval instead of repeating the entire jump.

At most 400 sampled points per start give a worst-case binomial standard error of 2.5 percentage points under independent sampling. Nearby depth samples are correlated, so this is a heuristic. The score discounts support by one plus squared residual in units of the configured error limit, then subtracts the larger visibility contradiction in either direction. A stale pose also has to agree with free space in older views. A distinct fit within twice the worst-case standard error blocks fusion. The full sample checks the winner again. The existing support and colour checks still apply. The motion check does not: the search starts at the tentative pose and only asks the next frame to follow it, so a return confirms itself 47 to 190 ms later with the same view. Continue also checks competing fits before locking.

A stale return needs a second view. A non-stale turntable view already restricted to tracking alone can guide the next crop after full refinement. The first implementation withheld a second frame as well, pushing fusion from frame 70 to 71 in both existing nine-frame loss tests. Another early version ran the full search on routine 47 to 94 ms cadence changes. On F3 it raised estimated median object error from 9.00 to 20.54 mm. A version without the older-view check could still accept a 179° opposite-side match.

Search remains synchronous. The tracker keeps one tentative pose and compares alternatives again on the next view. It cannot undo a later-disproved lock, does not keep several evolving tracks and cannot guarantee that starts cover every possible view. The runner-up test only protects against alternatives actually found. No stage 2 colour work, turntable axis estimate or change to the part crop is included.

## How to reproduce

Compare release builds of 46057e8 and 60bc965 with the pipeline example `track_bench` built with `--cfg colour_geometry`. The held-out baseline JSON inherited the candidate commit label from the harness environment. The executable was the saved 46057e8 baseline used on seeds 1–3, separate from the candidate executable. Run each seed with `--trace DIR --out DIR/track.json --seed N`. The additional cases use `--cases feature-return-same,feature-return-opposite,feature-return-unseen,feature-stall,feature-bracket`. For their baseline use ad4e6ca, which includes the cases and tests before the tracker change. The stall advances device time by 45 missing 66 ms periods. The unseen case substitutes a different object outside the scanned region. Only whether it locks after the substitution matters there.

The private replay test accepts `SCANCRAFT_REPLAY_GAPS=100+5,400+20` for example. It omits runs of logged rows per segment, counting from zero, and leaves original timestamps and colour pairing intact. Each gap length used three starts at 17%, 47% and 77% of the available start range in a single replay. Later returns can inherit earlier drift. For each gap compare the first accepted pose before the next omission with that same device time in the uninterrupted replay of the same build. Agreement with a drifting reference does not prove accuracy.

For the five Color passes with measured dots, compare the change in estimated orientation from last accepted before to first accepted after the gap against the interpolated platter turn. Exclude times outside the measured interval. Feature lacks its own dot truth. Its uninterrupted object error uses the supplied fitted constant-rate estimate. These estimates are for evaluation only.

## First bad returns on development seeds

One row per transition from a good tracked frame through missing, blank or lost inputs to an accepted bad pose. The frame number is one-based. A new error during continuous tracking is counted separately as drift, even if a recent return may have disturbed velocity. A bad run ends on the next correct tracked frame. This mechanical split cannot establish causation.

A diagnostic build registered the same frame from simulator truth in the first accepted world frame against the same pre-fusion model. The probe never updated tracking. Each fit shows inlier percent, residual mm and visibility conflict percent. The probe error gives the error in degrees and mm after fitting from truth. A probe that slides out of tolerance shows a weak or already corrupted model. A better truth fit shows a missed opportunity, without establishing that the original search covered that basin. The final column lists numerical advantages at logged precision, even tiny ones. It does not imply statistical significance. These probes reproduced every baseline event and point share on the 20 noisy Feature and Color cases per seed.

| Case | Seed | Frame | Winner | Accepted | From truth | Probe error | Evidence favouring truth |
| --- | ---: | ---: | --- | --- | --- | --- | --- |
| color-held | 1 | 40 | velocity | 96.4 / 0.339 / 0.5 | 96.5 / 0.262 / 0.0 | 0.00 / 0.20 | support, residual, visibility |
| color-table-26 | 1 | 41 | velocity | 91.1 / 0.348 / 0.0 | 90.3 / 0.373 / 0.0 | 1.66 / 8.18 | probe slides |
| color-table-fast | 1 | 9 | velocity | 82.3 / 0.449 / 0.0 | 82.3 / 0.283 / 0.0 | 0.13 / 0.70 | residual |
| color-vase | 1 | 16 | velocity | 98.0 / 0.296 / 0.0 | 92.0 / 0.301 / 0.0 | 0.68 / 2.15 | none |
| feature-covered | 1 | 134 | current | 81.7 / 0.440 / 2.4 | 82.8 / 0.267 / 0.0 | 0.19 / 0.89 | support, residual, visibility |
| feature-hand-fast | 1 | 102 | velocity | 96.6 / 0.330 / 1.6 | 98.2 / 0.262 / 0.1 | 0.00 / 0.09 | support, residual, visibility |
| feature-hand-fast | 1 | 135 | velocity | 81.3 / 0.551 / 3.0 | 98.6 / 0.260 / 0.0 | 0.00 / 0.04 | support, residual, visibility |
| feature-hand-normal | 1 | 58 | velocity | 86.9 / 0.425 / 0.5 | 94.2 / 0.274 / 0.0 | 0.00 / 0.10 | support, residual, visibility |
| feature-hand-normal | 1 | 195 | velocity | 97.5 / 0.286 / 0.4 | 97.8 / 0.264 / 0.1 | 0.06 / 0.08 | support, residual, visibility |
| feature-hand-slow | 1 | 166 | velocity | 96.4 / 0.450 / 0.0 | 95.8 / 0.275 / 0.0 | 0.07 / 0.28 | residual |
| feature-held-fast | 1 | 26 | velocity | 92.4 / 0.497 / 1.6 | 94.1 / 0.256 / 0.0 | 0.00 / 0.18 | support, residual, visibility |
| feature-held | 1 | 40 | velocity | 96.2 / 0.367 / 0.7 | 96.4 / 0.260 / 0.0 | 0.04 / 0.19 | support, residual, visibility |
| feature-knock | 1 | 230 | current | 81.1 / 0.566 / 3.1 | 93.1 / 0.274 / 0.0 | 0.00 / 0.10 | support, residual, visibility |
| feature-table-fast | 1 | 9 | velocity | 82.3 / 0.450 / 0.0 | 82.2 / 0.283 / 0.0 | 0.13 / 0.74 | residual |
| color-step | 2 | 152 | velocity | 98.5 / 0.311 / 0.6 | 98.2 / 0.265 / 0.5 | 0.09 / 0.44 | residual, visibility |
| color-table-normal | 2 | 129 | velocity | 93.7 / 0.436 / 0.5 | 93.4 / 0.256 / 0.1 | 0.14 / 0.20 | residual, visibility |
| feature-covered | 2 | 69 | velocity | 84.6 / 0.526 / 1.0 | 93.8 / 0.267 / 0.0 | 0.06 / 0.22 | support, residual, visibility |
| feature-covered | 2 | 80 | velocity | 97.6 / 0.342 / 0.1 | 97.4 / 0.290 / 0.1 | 0.06 / 0.20 | residual |
| feature-covered | 2 | 132 | current | 81.1 / 0.442 / 1.6 | 84.0 / 0.270 / 0.3 | 0.20 / 0.90 | support, residual, visibility |
| feature-hand-fast | 2 | 88 | velocity | 77.6 / 0.489 / 4.7 | 97.5 / 0.261 / 0.0 | 0.12 / 0.62 | support, residual, visibility |
| feature-hand-normal | 2 | 169 | velocity | 89.7 / 0.403 / 0.8 | 97.8 / 0.259 / 0.0 | 0.10 / 0.58 | support, residual, visibility |
| feature-knock | 2 | 129 | current | 74.4 / 0.544 / 7.7 | 94.4 / 0.265 / 0.0 | 0.08 / 0.35 | support, residual, visibility |
| feature-step | 2 | 152 | velocity | 98.8 / 0.257 / 0.1 | 98.4 / 0.258 / 0.5 | 0.10 / 0.54 | none |
| feature-table-normal | 2 | 129 | velocity | 93.7 / 0.446 / 0.5 | 93.5 / 0.254 / 0.1 | 0.13 / 0.62 | residual, visibility |
| color-step | 3 | 122 | velocity | 98.4 / 0.317 / 0.4 | 98.3 / 0.265 / 0.2 | 0.13 / 0.57 | residual, visibility |
| color-table-fast | 3 | 60 | velocity | 96.8 / 0.386 / 0.1 | 96.2 / 0.269 / 0.0 | 0.34 / 1.09 | residual, visibility |
| color-uneven | 3 | 44 | velocity | 95.6 / 0.373 / 0.0 | 94.8 / 0.270 / 0.0 | 0.10 / 0.46 | residual |
| color-uneven | 3 | 53 | velocity | 93.6 / 0.344 / 0.0 | 93.6 / 0.304 / 0.0 | 0.39 / 2.08 | residual |
| color-uneven | 3 | 109 | velocity | 96.5 / 0.372 / 0.1 | 96.1 / 0.279 / 0.0 | 0.61 / 2.04 | residual, visibility |
| color-uneven | 3 | 117 | velocity | 96.7 / 0.309 / 0.0 | 97.1 / 0.283 / 0.0 | 0.50 / 1.35 | support, residual |
| color-uneven | 3 | 144 | velocity | 95.7 / 0.475 / 1.6 | 95.7 / 0.284 / 0.2 | 0.35 / 1.13 | residual, visibility |
| feature-covered | 3 | 132 | current | 81.2 / 0.448 / 1.5 | 83.9 / 0.275 / 0.0 | 0.19 / 0.83 | support, residual, visibility |
| feature-hand-fast | 3 | 30 | velocity | 74.9 / 0.468 / 3.3 | 89.9 / 0.269 / 0.0 | 0.06 / 0.17 | support, residual, visibility |
| feature-hand-normal | 3 | 147 | velocity | 96.3 / 0.499 / 0.2 | 97.0 / 0.262 / 0.0 | 0.08 / 0.33 | support, residual, visibility |
| feature-hand-normal | 3 | 197 | velocity | 98.1 / 0.298 / 1.4 | 98.5 / 0.261 / 0.1 | 0.04 / 0.04 | support, residual, visibility |
| feature-hand-normal | 3 | 201 | velocity | 98.1 / 0.293 / 0.8 | 98.4 / 0.268 / 0.1 | 0.00 / 0.05 | support, residual, visibility |
| feature-hand-slow | 3 | 173 | velocity | 96.6 / 0.438 / 0.0 | 96.3 / 0.278 / 0.0 | 0.09 / 0.26 | residual |
| feature-held-fast | 3 | 7 | velocity | 93.4 / 0.475 / 0.0 | 93.3 / 0.296 / 0.0 | 0.06 / 0.20 | residual |
| feature-held | 3 | 51 | velocity | 58.8 / 0.741 / 6.4 | 83.1 / 0.298 / 0.0 | 0.40 / 2.11 | support, residual, visibility |
| feature-knock | 3 | 159 | current | 75.6 / 0.427 / 7.6 | 83.3 / 0.271 / 0.0 | 0.15 / 0.75 | support, residual, visibility |
| feature-step | 3 | 122 | velocity | 98.8 / 0.279 / 0.1 | 98.4 / 0.266 / 0.1 | 0.12 / 0.63 | residual |
| feature-table-fast | 3 | 60 | velocity | 96.8 / 0.384 / 0.1 | 96.2 / 0.264 / 0.1 | 0.24 / 0.76 | residual |
| feature-uneven | 3 | 109 | velocity | 96.6 / 0.370 / 0.0 | 95.8 / 0.265 / 0.0 | 0.40 / 1.27 | residual |
| feature-uneven | 3 | 144 | velocity | 95.8 / 0.457 / 1.3 | 95.9 / 0.270 / 0.1 | 0.26 / 0.97 | support, residual, visibility |

## Seeds 1, 2, 3

Numbers within a cell follow seed order. Wrong return and drift are shares of stored points. Lost and longest use the benchmark counts. Worst is across all accepted frames. The extra cases follow the default suite.

| Case | Build | Wrong return % | Drift % | Lost | Longest loss | Worst ° |
|---|---|---|---|---|---|---|
| color-hand-normal | old | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 0.42/0.51/0.39 |
| color-hand-normal | new | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 0.41/0.51/0.39 |
| color-held | old | 36.11/0.0/0.0 | 0.0/31.74/80.29 | 125/131/0 | 125/131/0 | 17.0/20.06/8.3 |
| color-held | new | 0.0/0.0/0.0 | 27.46/31.74/55.66 | 124/131/0 | 124/131/0 | 16.12/20.06/2.92 |
| color-step | old | 0.0/1.6/6.67 | 38.5/38.1/31.89 | 15/29/29 | 15/29/29 | 21.73/13.62/21.7 |
| color-step | new | 0.0/1.6/0.0 | 38.5/38.11/37.41 | 15/29/34 | 15/29/34 | 21.73/13.61/20.73 |
| color-table-26 | old | 19.71/0.0/0.0 | 0.0/10.2/12.68 | 133/138/137 | 133/138/137 | 20.26/22.1/20.71 |
| color-table-26 | new | 17.77/0.0/0.0 | 0.0/10.2/12.68 | 133/138/137 | 133/138/137 | 20.24/22.1/20.71 |
| color-table-fast | old | 0.0/0.0/0.95 | 35.58/0.0/0.0 | 77/37/4 | 77/37/4 | 19.18/0.67/1.19 |
| color-table-fast | new | 0.0/0.0/0.0 | 35.58/2.54/0.0 | 77/0/2 | 77/0/2 | 19.18/1.39/0.67 |
| color-table-normal | old | 0.0/0.73/0.0 | 0.0/0.0/13.79 | 142/0/134 | 142/0/134 | 0.36/1.54/19.88 |
| color-table-normal | new | 0.0/0.0/0.0 | 0.0/0.0/13.79 | 142/0/134 | 142/0/134 | 0.36/0.68/19.88 |
| color-table-normal-clean | old | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 0.76/0.76/0.76 |
| color-table-normal-clean | new | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 0.76/0.76/0.76 |
| color-uneven | old | 0.0/0.0/4.09 | 0.0/19.0/8.34 | 170/159/0 | 170/159/0 | 0.18/3.4/1.85 |
| color-uneven | new | 0.0/0.0/4.32 | 0.0/19.0/10.99 | 170/159/0 | 170/159/0 | 0.18/3.4/1.85 |
| color-vase | old | 9.83/0.0/0.0 | 83.8/24.31/93.25 | 5/72/0 | 5/72/0 | 19.38/97.99/33.93 |
| color-vase | new | 94.18/0.0/0.0 | 0.0/24.31/92.91 | 5/72/2 | 5/72/2 | 21.6/97.99/51.31 |
| feature-covered | old | 56.02/59.18/56.47 | 0.0/0.0/0.0 | 1/1/1 | 1/1/1 | 179.7/179.65/179.98 |
| feature-covered | new | 0.0/0.0/1.29 | 0.0/0.0/0.0 | 1/1/1 | 1/1/1 | 0.78/0.9/1.5 |
| feature-hand-fast | old | 1.47/38.68/77.1 | 0.0/0.0/0.0 | 0/0/29 | 0/0/29 | 5.99/11.74/177.83 |
| feature-hand-fast | new | 0.0/0.0/0.0 | 0.0/2.19/2.77 | 1/1/1 | 1/1/1 | 0.23/1.69/1.74 |
| feature-hand-normal | old | 0.76/0.38/1.55 | 1.13/0.75/0.0 | 0/0/0 | 0/0/0 | 3.77/3.65/1.69 |
| feature-hand-normal | new | 0.77/0.0/1.13 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 1.52/0.72/1.62 |
| feature-hand-normal-clean | old | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 0.21/0.21/0.21 |
| feature-hand-normal-clean | new | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 0.21/0.21/0.21 |
| feature-hand-slow | old | 0.59/0.0/0.58 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 2.05/0.4/1.83 |
| feature-hand-slow | new | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 0.45/0.4/0.42 |
| feature-held | old | 36.1/0.0/55.13 | 0.0/30.25/0.0 | 125/132/0 | 125/132/0 | 17.19/20.21/7.4 |
| feature-held | new | 0.0/0.0/0.0 | 35.04/30.25/48.14 | 124/132/0 | 124/132/0 | 16.07/20.21/2.44 |
| feature-held-fast | old | 5.05/0.0/0.61 | 48.73/0.0/49.27 | 126/159/0 | 126/159/0 | 35.91/0.43/2.01 |
| feature-held-fast | new | 0.0/0.0/0.62 | 31.9/0.0/52.24 | 140/159/0 | 140/159/0 | 6.12/0.17/2.59 |
| feature-knock | old | 19.68/51.97/47.27 | 0.0/0.0/0.0 | 105/7/35 | 105/7/35 | 177.94/11.75/123.93 |
| feature-knock | new | 0.78/0.39/0.0 | 0.0/0.0/0.0 | 9/8/9 | 9/8/9 | 1.39/1.03/0.87 |
| feature-step | old | 0.0/1.28/3.1 | 39.25/40.22/37.06 | 20/14/34 | 20/14/34 | 20.73/17.96/20.87 |
| feature-step | new | 0.0/1.28/3.1 | 39.25/40.22/37.07 | 20/14/34 | 20/14/34 | 20.73/17.95/20.87 |
| feature-table-fast | old | 0.0/0.0/0.95 | 30.74/0.0/0.0 | 76/37/4 | 76/37/4 | 22.43/0.33/1.1 |
| feature-table-fast | new | 0.0/0.0/0.0 | 30.74/0.91/0.0 | 76/2/2 | 76/2/2 | 22.43/1.06/0.32 |
| feature-table-normal | old | 0.0/0.73/0.0 | 0.0/0.0/15.66 | 142/0/135 | 142/0/135 | 0.24/1.72/18.35 |
| feature-table-normal | new | 0.0/0.0/0.0 | 0.0/0.0/15.66 | 142/0/135 | 142/0/135 | 0.24/0.83/18.35 |
| feature-table-normal-clean | old | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 0.52/0.52/0.52 |
| feature-table-normal-clean | new | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 0.52/0.52/0.52 |
| feature-table-slow | old | 0.0/0.0/0.0 | 3.62/0.0/0.0 | 0/0/0 | 0/0/0 | 4.27/0.44/0.45 |
| feature-table-slow | new | 0.0/0.0/0.0 | 3.62/0.0/0.0 | 0/0/0 | 0/0/0 | 4.27/0.44/0.45 |
| feature-uneven | old | 0.0/0.0/1.16 | 0.0/19.8/4.5 | 170/159/0 | 170/159/0 | 0.24/4.39/1.98 |
| feature-uneven | new | 0.0/0.0/0.53 | 0.0/19.8/4.53 | 170/159/0 | 170/159/0 | 0.24/4.39/1.98 |

| Case | Build | Wrong return % | Drift % | Lost | Longest loss | Worst ° |
|---|---|---|---|---|---|---|
| feature-bracket | old | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 35/40/40 | 35/40/40 | 0.41/0.35/0.7 |
| feature-bracket | new | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 1/1/1 | 1/1/1 | 0.41/0.35/0.26 |
| feature-return-opposite | old | 31.09/31.81/33.39 | 0.0/2.05/0.0 | 0/0/0 | 0/0/0 | 177.56/177.15/178.72 |
| feature-return-opposite | new | 0.0/0.0/0.82 | 0.0/0.0/0.0 | 18/18/18 | 18/18/18 | 0.83/0.68/1.04 |
| feature-return-same | old | 0.0/0.0/0.85 | 0.0/0.0/0.0 | 0/0/0 | 0/0/0 | 0.24/0.7/1.11 |
| feature-return-same | new | 0.0/0.0/0.8 | 0.0/0.0/0.0 | 1/1/1 | 1/1/1 | 0.54/0.7/1.22 |
| feature-return-unseen | old | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 35/40/35 | 35/40/35 | 0.16/0.92/0.14 |
| feature-return-unseen | new | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 35/40/35 | 35/40/35 | 0.16/0.92/0.14 |
| feature-stall | old | 3.6/27.04/22.11 | 49.84/0.0/0.0 | 52/98/99 | 52/98/99 | 1.55/19.73/22.79 |
| feature-stall | new | 1.66/27.04/22.11 | 30.34/0.0/0.0 | 1/98/99 | 1/98/99 | 1.55/19.73/22.79 |

### Frames from the scripted return to the first accepted pose

Counts include intervening drops and inputs left out by the benchmark. A zero is immediate. An exclamation mark means the pose failed the accuracy test. A pass already lost beforehand still counts. The unseen object should remain lost.

| Case | Build | Delay |
|---|---|---|
| feature-covered | old | 3!/1!/1! |
| feature-knock | old | 101!/0!/30! |
| feature-return-same | old | 0/0/0 |
| feature-bracket | old | lost/lost/lost |
| feature-stall | old | lost/lost/lost |
| feature-return-opposite | old | 0!/0!/0! |
| feature-return-unseen | old | lost/lost/lost |
| feature-covered | new | 3/1/1 |
| feature-knock | new | 1/1/2 |
| feature-return-same | new | 1/1/1! |
| feature-bracket | new | 1/1/1 |
| feature-stall | new | 3/lost/lost |
| feature-return-opposite | new | 19/18/18 |
| feature-return-unseen | new | lost/lost/lost |

## Seeds 6, 7, 8, 9, 10

Numbers within a cell follow seed order. Wrong return and drift are shares of stored points. Lost and longest use the benchmark counts. Worst is across all accepted frames. The extra cases follow the default suite.

| Case | Build | Wrong return % | Drift % | Lost | Longest loss | Worst ° |
|---|---|---|---|---|---|---|
| color-hand-normal | old | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.51/0.54/0.57/0.46/0.57 |
| color-hand-normal | new | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.51/0.54/0.57/0.46/0.57 |
| color-held | old | 0.48/1.46/0.0/0.0/0.63 | 0.0/28.71/28.35/26.34/0.0 | 0/126/122/126/0 | 0/126/122/126/0 | 1.15/16.47/19.26/18.1/1.53 |
| color-held | new | 0.0/0.0/0.0/0.0/0.0 | 0.0/28.72/28.35/26.34/0.0 | 0/126/122/126/0 | 0/126/122/126/0 | 0.68/16.43/19.26/18.1/0.51 |
| color-step | old | 0.0/0.0/2.96/6.29/36.34 | 54.16/54.95/52.9/17.08/18.13 | 0/0/0/100/0 | 0/0/0/100/0 | 2.96/2.76/2.63/2.7/2.81 |
| color-step | new | 0.0/0.0/0.0/6.29/36.34 | 52.59/53.97/47.32/17.08/18.13 | 0/0/0/100/0 | 0/0/0/100/0 | 2.74/2.76/2.26/2.7/2.81 |
| color-table-26 | old | 0.0/1.26/0.0/0.76/0.0 | 19.87/13.91/19.46/0.84/0.0 | 134/0/131/0/0 | 134/0/131/0/0 | 23.98/2.47/18.88/1.56/0.71 |
| color-table-26 | new | 0.0/0.84/0.0/0.37/0.0 | 19.87/0.0/19.46/0.84/0.0 | 134/0/131/0/0 | 134/0/131/0/0 | 23.98/1.76/18.88/1.35/0.71 |
| color-table-fast | old | 0.0/0.0/0.0/0.0/1.08 | 23.15/5.01/21.47/5.23/0.88 | 69/78/68/75/0 | 69/78/68/75/0 | 22.44/2.44/19.96/2.31/2.81 |
| color-table-fast | new | 0.0/0.0/0.0/0.0/0.0 | 23.19/5.01/5.17/5.23/0.0 | 69/78/72/75/0 | 69/78/72/75/0 | 22.36/2.44/1.77/2.31/0.56 |
| color-table-normal | old | 0.0/3.03/0.0/48.92/0.98 | 0.0/0.0/0.0/1.28/0.0 | 0/155/156/0/0 | 0/155/156/0/0 | 0.87/1.09/0.52/3.82/1.52 |
| color-table-normal | new | 0.0/3.03/0.0/0.0/0.98 | 0.0/0.0/0.0/50.57/0.0 | 0/155/156/0/0 | 0/155/156/0/0 | 0.86/1.09/0.52/1.9/1.52 |
| color-table-normal-clean | old | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.76/0.76/0.76/0.76/0.76 |
| color-table-normal-clean | new | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.76/0.76/0.76/0.76/0.76 |
| color-uneven | old | 0.0/0.0/0.0/0.0/0.0 | 4.21/2.81/28.03/4.32/35.59 | 0/0/139/0/140 | 0/0/139/0/140 | 1.91/1.78/20.21/1.74/25.22 |
| color-uneven | new | 0.0/0.0/0.0/0.0/0.0 | 5.12/2.78/28.03/3.69/35.59 | 28/0/139/0/140 | 28/0/139/0/140 | 1.91/1.83/20.23/1.74/25.22 |
| color-vase | old | 1.92/0.0/0.0/0.0/0.0 | 7.85/1.86/0.0/19.71/93.89 | 44/118/154/40/0 | 44/118/154/40/0 | 144.05/1.02/0.4/155.59/30.54 |
| color-vase | new | 1.92/0.0/0.0/0.0/0.0 | 7.85/1.86/0.0/19.71/93.68 | 44/118/154/40/9 | 44/118/154/40/9 | 144.05/1.02/0.4/155.59/6.55 |
| feature-covered | old | 58.45/55.79/55.56/55.29/56.19 | 0.0/0.0/0.0/0.0/0.0 | 1/1/1/1/1 | 1/1/1/1/1 | 179.99/179.93/180.0/179.98/179.98 |
| feature-covered | new | 0.0/1.28/0.0/0.86/0.0 | 0.87/0.0/1.29/0.0/0.0 | 1/1/1/1/1 | 1/1/1/1/1 | 1.09/1.61/1.13/1.43/0.22 |
| feature-hand-fast | old | 75.64/4.43/29.58/40.46/61.85 | 0.0/6.59/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 10.17/10.12/13.58/11.25/10.48 |
| feature-hand-fast | new | 0.0/0.0/0.0/0.0/0.0 | 2.86/0.0/0.0/1.46/0.0 | 1/1/1/1/1 | 1/1/1/1/1 | 1.74/0.56/0.82/1.2/0.34 |
| feature-hand-normal | old | 0.38/1.16/0.0/0.0/2.97 | 0.0/0.0/0.0/1.1/1.49 | 0/0/0/0/0 | 0/0/0/0/0 | 3.56/2.42/0.72/1.28/4.87 |
| feature-hand-normal | new | 0.0/0.75/0.0/0.0/0.0 | 0.0/0.0/0.0/1.1/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.83/1.41/0.73/1.28/0.63 |
| feature-hand-normal-clean | old | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.21/0.21/0.21/0.21/0.21 |
| feature-hand-normal-clean | new | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.21/0.21/0.21/0.21/0.21 |
| feature-hand-slow | old | 0.6/0.0/0.0/0.0/0.59 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 1.0/0.49/0.97/0.47/1.58 |
| feature-hand-slow | new | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.44/0.48/0.38/0.47/0.55 |
| feature-held | old | 0.48/1.52/0.0/0.0/0.63 | 0.0/34.95/33.33/27.75/0.0 | 0/128/122/126/0 | 0/128/122/126/0 | 1.3/15.27/30.02/18.58/1.64 |
| feature-held | new | 0.0/0.0/0.0/0.0/0.0 | 0.0/27.57/33.33/27.75/0.0 | 0/128/122/126/0 | 0/128/122/126/0 | 0.5/15.31/30.02/18.58/0.56 |
| feature-held-fast | old | 1.67/0.0/0.0/50.52/0.0 | 57.91/54.44/40.49/11.08/45.34 | 124/129/133/37/129 | 124/129/133/37/129 | 34.12/37.19/36.05/2.03/27.87 |
| feature-held-fast | new | 0.0/0.0/0.0/50.79/0.0 | 48.25/55.11/8.82/11.01/43.17 | 125/130/154/37/130 | 125/130/154/37/130 | 33.72/34.34/2.82/2.01/21.39 |
| feature-knock | old | 4.38/30.46/43.61/28.99/38.53 | 0.0/0.0/0.0/0.0/0.0 | 7/78/8/7/8 | 7/43/8/7/8 | 8.07/121.01/8.02/9.82/8.61 |
| feature-knock | new | 0.0/0.78/0.0/0.0/1.18 | 0.77/0.0/0.0/0.0/0.0 | 8/8/9/8/9 | 8/8/9/8/9 | 1.08/1.4/0.85/0.29/1.63 |
| feature-step | old | 0.0/0.0/2.96/6.03/35.34 | 51.33/56.46/44.1/18.45/18.62 | 0/0/0/100/0 | 0/0/0/100/0 | 2.12/2.31/2.59/2.11/2.34 |
| feature-step | new | 0.0/0.0/0.0/6.03/35.34 | 51.33/56.46/48.8/18.45/18.62 | 0/0/0/100/0 | 0/0/0/100/0 | 2.12/2.29/2.31/2.11/2.34 |
| feature-table-fast | old | 0.0/0.0/0.0/0.0/1.08 | 23.15/5.01/21.44/5.24/0.88 | 69/78/68/75/0 | 69/78/68/75/0 | 22.45/2.4/20.04/2.51/2.83 |
| feature-table-fast | new | 0.0/0.0/0.0/0.0/0.0 | 23.15/5.01/5.14/5.24/0.0 | 69/78/72/75/2 | 69/78/72/75/2 | 22.43/2.4/1.93/2.51/0.37 |
| feature-table-normal | old | 0.0/3.03/0.0/48.25/0.0 | 0.0/11.91/0.0/0.0/0.0 | 0/155/156/0/0 | 0/155/156/0/0 | 0.67/1.61/0.52/3.66/0.83 |
| feature-table-normal | new | 0.0/3.03/0.0/1.2/0.0 | 0.0/11.91/0.0/16.02/0.0 | 0/155/156/0/0 | 0/155/156/0/0 | 0.43/1.61/0.52/1.56/0.83 |
| feature-table-normal-clean | old | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.52/0.52/0.52/0.52/0.52 |
| feature-table-normal-clean | new | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.52/0.52/0.52/0.52/0.52 |
| feature-table-slow | old | 0.0/0.0/0.0/0.0/0.0 | 4.79/0.0/0.0/0.0/3.73 | 0/0/0/0/0 | 0/0/0/0/0 | 7.0/0.37/0.45/0.49/8.86 |
| feature-table-slow | new | 0.0/0.0/0.0/0.0/0.0 | 4.85/0.0/0.0/0.0/3.73 | 0/0/0/0/0 | 0/0/0/0/0 | 6.99/0.37/0.44/0.48/8.87 |
| feature-uneven | old | 0.0/0.46/0.0/1.23/0.0 | 3.21/3.77/35.11/3.2/20.08 | 0/0/139/0/143 | 0/0/139/0/143 | 1.9/1.81/20.05/1.74/22.06 |
| feature-uneven | new | 0.0/0.47/0.0/1.23/0.0 | 3.9/3.72/32.72/3.2/20.08 | 28/0/139/0/143 | 28/0/139/0/143 | 1.9/1.83/20.08/1.74/22.06 |

| Case | Build | Wrong return % | Drift % | Lost | Longest loss | Worst ° |
|---|---|---|---|---|---|---|
| feature-bracket | old | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 34/38/40/40/37 | 34/38/40/40/37 | 0.4/0.21/0.15/0.45/0.15 |
| feature-bracket | new | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 1/1/1/1/1 | 1/1/1/1/1 | 0.4/0.2/0.18/0.45/0.15 |
| feature-return-opposite | old | 32.9/30.15/26.62/28.83/30.66 | 0.73/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 177.66/177.59/178.45/177.58/177.18 |
| feature-return-opposite | new | 0.0/0.9/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 17/18/19/16/17 | 17/18/19/16/17 | 0.79/1.25/0.76/0.82/0.79 |
| feature-return-same | old | 0.0/0.0/0.0/0.0/1.5 | 0.0/0.0/0.0/0.0/0.0 | 0/0/0/0/0 | 0/0/0/0/0 | 0.7/0.66/0.2/0.84/3.91 |
| feature-return-same | new | 3.06/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 1/1/1/1/1 | 1/1/1/1/1 | 2.13/0.66/0.6/0.84/0.85 |
| feature-return-unseen | old | 0.0/0.0/0.0/1.04/1.06 | 0.0/0.0/0.0/0.0/1.05 | 36/34/38/40/39 | 36/34/38/40/39 | 0.69/0.78/0.61/1.46/3.52 |
| feature-return-unseen | new | 0.0/0.0/0.0/0.0/0.0 | 0.0/0.0/0.0/0.0/0.0 | 36/34/38/40/39 | 36/34/38/40/39 | 0.69/0.78/0.61/0.15/0.89 |
| feature-stall | old | 43.18/0.0/3.39/57.19/41.65 | 0.0/24.53/0.0/0.0/0.0 | 45/95/120/58/45 | 45/95/120/58/45 | 2.72/18.64/1.58/3.44/1.95 |
| feature-stall | new | 0.51/0.0/3.39/0.5/1.18 | 2.64/24.53/0.0/24.52/0.0 | 1/95/120/1/1 | 1/95/120/1/1 | 1.51/18.65/1.58/1.68/1.23 |

### Frames from the scripted return to the first accepted pose

Counts include intervening drops and inputs left out by the benchmark. A zero is immediate. An exclamation mark means the pose failed the accuracy test. A pass already lost beforehand still counts. The unseen object should remain lost.

| Case | Build | Delay |
|---|---|---|
| feature-covered | old | 1!/1!/1!/1!/2! |
| feature-knock | old | 0!/33!/0!/0!/0! |
| feature-return-same | old | 0/0/0/0/0 |
| feature-bracket | old | lost/lost/lost/lost/lost |
| feature-stall | old | 46/lost/lost/lost/46 |
| feature-return-opposite | old | 0!/0!/0!/0!/0! |
| feature-return-unseen | old | lost/lost/lost/lost/lost |
| feature-covered | new | 1/1/1/1/2 |
| feature-knock | new | 1/1/1/1/2 |
| feature-return-same | new | 2!/1/1/1/1 |
| feature-bracket | new | 1/1/1/1/1 |
| feature-stall | new | 1/lost/lost/1/1 |
| feature-return-opposite | new | 18/18!/19/18/18 |
| feature-return-unseen | new | lost/lost/lost/lost/lost |

## Regressions flagged by track_compare.py

The comparison uses the full default sets. The additional scenes are shown separately in the tables above.

| Seed | Case | Metric | Old | New | Change / limit |
|---|---|---|---|---|---|
| 3 | color-uneven | error at 270 deg, position | 0.69 mm | 1.73 mm | 2.1 x |
| 3 | feature-uneven | error at 270 deg, position | 0.90 mm | 1.49 mm | 1.2 x |
