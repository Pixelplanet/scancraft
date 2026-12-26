# Colour placement on Continue and after loss, 2026-12-26

With the reviewed Continue fixes in both builds, **30 of 75 stops returned correctly, up from 27, with zero wrong locks**. All four gains were on F2, F3 and F75. One XFs stop regressed. On gaps one wrong return became right. Six other wrong returns remain.

## Implementation and limits

- Live Continue and multi-session replay pass the earlier JPEG views to the colour recorder separately from new texture output. A reopened project uses the existing stored JPEGs, camera calibration, sensor poses and depth keyframes. There is no format change.
- On demand, project the nearest retained dense depth view into each colour camera. Drop unsupported corners and depth edges. Detect FAST corners and describe them with steered BRIEF at half resolution, retaining up to 600 supported corners per image. Cache the index while the view count stays the same. The matcher takes the current RGB frame, cloud and stored views through the recorder and tracker. It needs no axis, speed or platter.
- Mutual descriptor matches propose a rigid pose by 3D RANSAC and a consensus refit. Require spatial spread, at least half the pairs and 20 inliers. A competing view with at least 12 consistent pairs more than 8 degrees or 4 mm away at the patch vetoes the colour choice. This catches repeats visible in the archive. An unseen duplicate cannot be ruled out.
- Refine by point-to-plane registration. On a turntable Continue also compare starts from nearby depth views and the current pose, search along the weakest direction and check against stored fit quality. Reject disagreement, poor support and visibility conflicts. Two consistent registrations at increasing device and RGB times are required for a colour lock. Tentative frames do not fuse. An independent shape lock must agree with an outstanding colour proposal. No proposal leaves the shape search available.
- Continue uses both Feature and Color. After loss the archived matcher runs for Feature and turntable Color. Handheld Color keeps its existing return estimator. An earlier trial letting archived views override it introduced a wrong return, so that path was removed. The matcher does not change ordinary frame-to-frame colour tracking, the joint solver or the hand-turned workflow.

## Paired offline replay

Before is `2b956407`, after is `c0e375c6` including that same revision. Each run starts from the recording beginning. An evaluation-only replay hook starts a fresh pipeline for a stop, carries over the region and, in the colour build, the prior pictures. For a gap it drops inputs without restarting. Both preserve device times. Each first tracking or slow pose in the next 30 frames is compared at the same timestamp with a fresh uninterrupted run of the reviewed base. Right requires both <=10 mm camera translation and <=3 degrees rotation. F3 uses the same rule despite known reference drift. These are agreements with replay, not ground truth.

Triples are **right / wrong / not found**.

| Continue | Before | After |
| --- | --- | --- |
| F75 | 8/0/6 | 9/0/5 |
| F2 | 1/0/13 | 2/0/12 |
| F3 | 1/0/13 | 3/0/11 |
| XF | 7/0/7 | 7/0/7 |
| XFs | 5/0/9 | 4/0/10 |
| cl1 | 5/0/0 | 5/0/0 |
| **All** | **27/0/48** | **30/0/45** |
| Skip 0 | 11/0/9 | 13/0/7 |
| Skip 20 | 12/0/21 | 13/0/20 |
| Skip 60 | 4/0/18 | 4/0/18 |

Recovered stops (stop/skip, angle, mm) were F75 150/0 (0.09°, 0.33), F2 600/0 (0.54°, 3.03), F3 300/0 (1.12°, 6.64) and F3 300/20 (1.09°, 6.26). None of the 30 right locks went lost again in the remaining window. The most frequent reason per missed stop was alike in 16, flat in 10, residual in 8 and unspecified in 11. XFs 450/0 previously locked on the fourth input. Colour disagreement prevented that lock and later views were predominantly flat or above the residual limit. No net gain at 60 skipped frames. A side outside the archive, weak print or conflicting views cannot supply a reliable colour choice.

| Gap | Before | After |
| --- | --- | --- |
| F75 | 1/0/1 | 1/0/1 |
| F2 | 2/0/0 | 2/0/0 |
| F3 | 0/1/1 | 0/1/1 |
| XF | 2/0/0 | 2/0/0 |
| XFs | 2/0/0 | 2/0/0 |
| C2 | 0/2/0 | 1/1/0 |
| C3 | 0/2/0 | 0/2/0 |
| C60 | 1/1/0 | 1/1/0 |
| XC | 0/0/2 | 0/0/2 |
| XCs | 1/1/0 | 1/1/0 |
| cl1 | 2/0/0 | 2/0/0 |
| cl2 | 1/0/1 | 1/0/1 |
| cl3 | 1/0/1 | 1/0/1 |
| **All** | **13/7/6** | **14/6/6** |
| Skip 20 | 7/3/3 | 8/2/3 |
| Skip 60 | 6/4/3 | 6/4/3 |

Gaps start after 150 frames (65 for cl2). C2 skip 20 moved from 3.58° / 17.80 mm to 2.20° / 9.70 mm, narrowly inside the limit. The five remaining wrong Color returns lock on the first input, before any two-picture confirmation, through the existing fallback. F3 skip 20 still misses on translation (2.73° / 13.89 mm). Both builds lose tracking again after the initial right return on cl2 and cl3 skip 60 (8 and 2 frames respectively). First-lock scores do not measure subsequent stability.

## Processing time

CSV processing milliseconds per input from resumption through first lock inclusive, or all 30 on a miss. First-frame medians include on-demand index construction. Runs were sequential at below-normal priority on a shared laptop, with variable load. These are observed costs, not isolated benchmarks.

| Window | Frames before / after | Median before / after | p95 before / after | First median before / after | Later median before / after |
| --- | --- | --- | --- | --- | --- |
| Continue | 1534 / 1465 | 107.0 / 120.1 | 296.1 / 451.8 | 122.9 / 527.6 | 105.3 / 114.9 |
| Gap | 223 / 225 | 62.8 / 78.5 | 197.3 / 314.4 | 68.4 / 214.8 | 61.8 / 76.3 |

The slowest Continue input rose from 739.0 to 1859.1 ms. The index is lazy but building all views at once can cause a visible pause. Incremental indexing is a follow-up. Before each interruption all 29,850 stop-prefix and 3,730 gap-prefix rows matched the uninterrupted reference exactly in logged pose, state, relocalization, inliers, RMS, conflict, keyframe and loss reason. Prefix median processing times were 61.5 / 60.3 ms and 62.3 / 56.5 ms respectively. No measured slowdown there. CSV precision does not establish binary identity of the entire model.

## Validation

Ran `cargo test --release --no-fail-fast -p scancraft-slam -p scancraft-color -p scancraft-pipeline -p scancraft -- --skip discovery`. All 1,394 passed (app including end-to-end 983, colour 16, pipeline 199, SLAM 196), 69 ignored and two filtered. The app build still warns about the unused `window_for` method. No live scanner run.

Simulator coverage includes twins with distinct print in Feature and Color, repeated print, blank and dark images, serialized views, 20/60-frame gaps with repeated RGB timestamps, and a single stored view with print on under 10% of a plane. The last case isolates weak shape evidence, not the full platter simulator matrix of Continue report F. A project test writes, reopens and rebuilds a pass, then matches its saved JPEG and checks it is not emitted again. Disabling archived matching made the original five pipeline cases and project test fail (the negative cases include a positive control). Withholding the saved picture also made the small-print case fail. All six pipeline cases passed again after restoration.
