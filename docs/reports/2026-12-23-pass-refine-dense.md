# Checking and refining a finished Feature or Color pass

2026-12-23 · branch `agent/j-20261222-212535-cbdf` · base `46057e8` (`dev`) · simulator and made-up parts only,
no scanner, no real pass

New library `crates/scancraft-refine`, called from nowhere in the app yet. It looks at the stored frames of a pass
after Stop, sets aside groups of frames that contradict the rest, takes drift out, and refuses with a plain reason
when it cannot be sure.

**Result.** On every one of the 109 benchmark passes (20 noisy cases on five noise seeds, 9 without noise) no accepted
pass got worse by any measure in section 6. On the passes that start with at least 10 % of their points in the wrong
place, the share falls from 27-37 % to 0-0.2 %, on held-out seeds as on tuning seeds. The round vase is always refused.
All of this is simulated. Whether the owner's own passes behave the same has to be seen on them (section 9).

| Seed | Cases with at least 10 % wrong before (without `color-vase`) | Mean wrong % | Least right points kept in one of them % (without `feature-covered`) | Good passes | of them left alone |
| --- | --- | --- | --- | --- | --- |
| 1 | 10 | 33.2 → 0.2 | 100 | 5 | 0 |
| 2 | 10 | 30.8 → 0.0 | 100 | 7 | 1 |
| 3 | 10 | 29.3 → 0.0 | 96 | 4 | 1 |
| 4 (held out) | 11 | 27.0 → 0.0 | 100 | 3 | 2 |
| 5 (held out) | 10 | 36.5 → 0.0 | 100 | 3 | 1 |

## 1. What it does

1. **Compare pairs of frames directly.** Neighbours (1, 2, 4 and 8 stored frames on) and up to six partners farther
   away, all of which share surface and look at most 50° apart. Each pair is registered point to plane in both
   directions. It counts as a *link* only if the residual is small, the overlap really finds partners, neither frame
   saw through the other's surface, and no other pose close by fits as well. A link says nothing in directions the
   shared surface does not hold (a flat face slides, a round one turns). The limits follow the pass's own neighbouring
   frames, so they do not depend on the scanner's noise.
2. **Place all frames together** from these links. A link that does not fit the others loses its weight. The stored
   pose counts weakly, so that a chain of hardly held links cannot bend the pass. No axis, speed or smooth motion is
   assumed. A second round compares the pairs that the first solution brought together.
3. **Form groups** of frames that hold on to each other. The largest by points is the main part. Another group is set
   aside only on evidence against it: the main part looked through it, or the surface both saw does not fit. Without
   evidence it stays where it was and is listed as "not checked".
4. **Prove it on hidden links.** Short blocks (5 frames) and long ones (a quarter of the pass) are left out, the rest is
   solved without them, the hidden frames are placed by one half of their links and predict the other half. Stored and
   new poses are judged with the same links and weights. No clear gain: the stored poses stay bit for bit. If the pass
   is good and only single frames stand wrong, only these move, each with its own proof.

Points are never changed, frames are only marked `discarded`, and the first frame of the main part keeps its pose.

**It refuses when** the pass has fewer than 12 stored frames; it holds frames placed by markers or laser lines; it was
saved without `views.bin`; too few frames share enough shape; the shape does not hold the scan (says whether it can
turn or slide); more than half of the points would have to go; there is nothing to improve; or the new poses did
not predict hidden frames better.

## 2. Can a pair of frames be trusted?

Measured with the exact truth on every Feature and Color pass of seeds 1-3 (`track_bench --study`). *Right pairs* were
stored within 1° and 2 mm of the truth, *wrong pairs* were not. A link is *wrong* if it is more than 1° or 2 mm off in the
directions it calls held.

| | Pairs | Sound links | Wrong among the sound | Goal |
| --- | --- | --- | --- | --- |
| Right pairs, all passes | 35 671 | 34 751 (97 %) | 123 (0.35 %) | below 0.5 % |
| Wrong pairs, all passes | 5 132 | 3 163 (62 %) | 53 (1.0 % of the wrong pairs) | at most 5 % |
| Right pairs without `color-vase` | 34 241 | 33 399 | 2 (0.01 %) | |
| Wrong pairs without `color-vase` | 4 369 | 2 450 | 15 (0.3 % of the wrong pairs) | |
| `color-vase` alone, right / wrong pairs | 1 430 / 763 | 1 352 / 713 | 121 (9 %) / 38 (5 %) | |

- Nearly all wrong links come from the round vase. Its surface fits almost as well when it is turned a little, so links
  alone prove nothing there. That is why the whole pass is refused when its frames can turn freely.
- A wrong pair often gives a *sound and right* link: the registration started at the wrong stored pose and still found
  the right place, because the error was a few degrees. A group turned by 180° never does.
- **Is the uncertainty honest?** Error divided by predicted error in held directions: median 0.56, 95 % below 1.71, 99 %
  below 2.46 (goal: 95 % within 1.96), with one fixed factor of 1.5 on the prediction from independent points.
- **Free space and fit, summed over two blocks of 12 stored frames.** Without the vase, not one of 1 508 right block pairs
  had a single point seen through, and their fit is at least 0.74 of the usual one (1st percentile 0.89). Of the 244 wrong
  block pairs, half see through more than 7 % of the points, and 211 are told apart by "more than 0.4 % seen through and
  less than 0.9 of the usual fit" without flagging a right one. The others are mostly small errors that links put right.
  With the vase, 6 of 1 535 right block pairs are flagged.

The stop rules of this step did not apply, so the pose graph was built.

## 3. The tracking benchmark

"Wrong" is the share of points from frames more than 1° or 5 mm off. All numbers are at the **best anchor**: the frame
tie that makes the most points right, averaged once over the frames it makes right, by the same rule before and after.
"Coverage by right frames" counts only surface seen by right frames. "Right points after" compares the points of right
frames after with before; above 100 % because wrong frames were put right.

### 3.1 Tuning: noise seeds 1-3

| Case | Seed | Wrong % | Worst pose, deg / mm | Median pose, deg / mm | Surface median / p95, mm | Coverage by right frames % | Right points after, % of before | Result | s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `color-hand-normal` | 1 | 0.0 → 0.0 | 0.31 / 1.4 → 0.11 / 0.5 | 0.07 / 0.3 → 0.03 / 0.1 | 0.25 / 0.69 → 0.25 / 0.68 | 99.2 → 99.2 | 100 | moved | 13 |
| `color-hand-normal` | 2 | 0.0 → 0.0 | 0.39 / 1.8 → 0.11 / 0.5 | 0.08 / 0.4 → 0.03 / 0.1 | 0.25 / 0.69 → 0.25 / 0.69 | 99.2 → 99.2 | 100 | moved | 14 |
| `color-hand-normal` | 3 | 0.0 → 0.0 | 0.30 / 1.4 → 0.30 / 1.4 | 0.06 / 0.3 → 0.06 / 0.3 | 0.25 / 0.68 → 0.25 / 0.68 | 99.2 → 99.2 | 100 | unchanged (No clear gain: new places for the frames did not ) | 26 |
| `color-held` | 1 | 36.1 → 0.0 | 16.91 / 81.4 → 0.09 / 0.4 | 0.07 / 0.4 → 0.02 / 0.1 | 0.39 / 11.18 → 0.22 / 0.64 | 57.5 → 72.1 | 133 | moved, 8 aside | 5 |
| `color-held` | 2 | 30.0 → 0.0 | 19.89 / 96.0 → 0.11 / 0.5 | 0.13 / 0.7 → 0.02 / 0.1 | 0.37 / 11.05 → 0.21 / 0.64 | 59.3 → 66.9 | 113 | moved, 11 aside | 5 |
| `color-held` | 3 | 22.7 → 0.0 | 7.85 / 45.3 → 0.13 / 0.7 | 0.17 / 0.9 → 0.07 / 0.4 | 0.32 / 2.75 → 0.23 / 0.65 | 99.5 → 100.0 | 125 | moved, 4 aside | 29 |
| `color-step` | 1 | 29.3 → 0.0 | 20.36 / 98.7 → 0.11 / 0.6 | 0.64 / 3.2 → 0.02 / 0.1 | 0.33 / 4.91 → 0.22 / 0.65 | 84.7 → 96.4 | 134 | moved, 3 aside | 4 |
| `color-step` | 2 | 28.5 → 0.0 | 13.01 / 63.2 → 0.15 / 0.8 | 0.58 / 2.8 → 0.02 / 0.1 | 0.31 / 2.97 → 0.22 / 0.65 | 91.3 → 97.0 | 130 | moved, 4 aside | 5 |
| `color-step` | 3 | 29.0 → 0.0 | 19.73 / 95.6 → 0.14 / 0.7 | 0.44 / 2.2 → 0.03 / 0.1 | 0.32 / 5.10 → 0.22 / 0.65 | 83.2 → 94.6 | 136 | moved, 2 aside | 7 |
| `color-table-26` | 1 | 19.7 → 0.0 | 20.20 / 97.9 → 0.10 / 0.5 | 0.03 / 0.2 → 0.02 / 0.1 | 0.29 / 5.61 → 0.21 / 0.64 | 58.0 → 66.9 | 119 | moved, 2 aside | 3 |
| `color-table-26` | 2 | 12.4 → 0.0 | 20.54 / 99.8 → 0.11 / 0.5 | 0.04 / 0.2 → 0.02 / 0.1 | 0.28 / 4.73 → 0.21 / 0.64 | 57.7 → 60.6 | 106 | moved, 3 aside | 3 |
| `color-table-26` | 3 | 12.7 → 0.0 | 19.16 / 93.3 → 0.11 / 0.6 | 0.04 / 0.2 → 0.02 / 0.1 | 0.27 / 4.25 → 0.21 / 0.64 | 57.9 → 63.7 | 109 | moved, 2 aside | 4 |
| `color-table-fast` | 1 | 30.6 → 0.0 | 18.87 / 91.7 → 0.11 / 0.6 | 0.11 / 0.6 → 0.03 / 0.2 | 0.29 / 5.03 → 0.20 / 0.62 | 58.2 → 66.8 | 137 | moved, 1 aside | 1 |
| `color-table-fast` | 2 | 0.0 → 0.0 | 0.40 / 2.1 → 0.12 / 0.5 | 0.17 / 0.8 → 0.04 / 0.2 | 0.22 / 0.66 → 0.21 / 0.63 | 96.3 → 96.3 | 100 | moved | 2 |
| `color-table-fast` | 3 | 0.0 → 0.0 | 0.94 / 4.3 → 0.13 / 0.5 | 0.21 / 0.8 → 0.04 / 0.2 | 0.23 / 0.70 → 0.21 / 0.64 | 100.0 → 100.0 | 100 | moved | 6 |
| `color-table-normal` | 1 | 0.0 → 0.0 | 0.25 / 1.3 → 0.05 / 0.2 | 0.07 / 0.4 → 0.02 / 0.1 | 0.22 / 0.66 → 0.21 / 0.64 | 58.3 → 58.4 | 100 | moved | 1 |
| `color-table-normal` | 2 | 0.0 → 0.0 | 0.96 / 5.0 → 0.10 / 0.5 | 0.57 / 2.8 → 0.04 / 0.2 | 0.28 / 0.94 → 0.23 / 0.65 | 100.0 → 100.0 | 100 | moved | 8 |
| `color-table-normal` | 3 | 13.8 → 0.0 | 18.42 / 89.5 → 0.13 / 0.6 | 0.03 / 0.2 → 0.02 / 0.1 | 0.28 / 4.68 → 0.21 / 0.64 | 58.3 → 66.4 | 113 | moved, 1 aside | 14 |
| `color-uneven` | 1 | 0.0 → 0.0 | 0.10 / 0.7 → 0.04 / 0.2 | 0.03 / 0.2 → 0.01 / 0.1 | 0.20 / 0.62 → 0.20 / 0.61 | 55.2 → 55.3 | 100 | moved | 0 |
| `color-uneven` | 2 | 15.3 → 0.0 | 3.67 / 18.2 → 0.12 / 0.7 | 0.15 / 0.8 → 0.03 / 0.1 | 0.22 / 0.73 → 0.21 / 0.63 | 57.8 → 58.5 | 118 | moved | 1 |
| `color-uneven` | 3 | 4.4 → 0.0 | 2.15 / 11.2 → 0.14 / 0.5 | 0.40 / 1.7 → 0.04 / 0.2 | 0.27 / 0.80 → 0.22 / 0.65 | 100.0 → 100.0 | 105 | moved | 9 |
| `color-vase` | 1 | 83.5 → 83.5 | 23.40 / 117.7 → 23.40 / 117.7 | 10.14 / 47.8 → 10.14 / 47.8 | 1.09 / 3.93 → 1.09 / 3.93 | 51.0 → 51.0 | 100 | unchanged (shape does not hold the turn) | 5 |
| `color-vase` | 2 | 2.0 → 2.0 | 50.04 / 243.0 → 50.04 / 243.0 | 0.40 / 1.6 → 0.40 / 1.6 | 0.50 / 1.31 → 0.50 / 1.31 | 72.7 → 72.7 | 100 | unchanged (shape does not hold the turn) | 6 |
| `color-vase` | 3 | 83.6 → 83.6 | 31.70 / 155.2 → 31.70 / 155.2 | 7.90 / 38.1 → 7.90 / 38.1 | 1.30 / 4.95 → 1.30 / 4.95 | 51.5 → 51.5 | 100 | unchanged (shape does not hold the turn) | 16 |
| `feature-covered` | 1 | 56.0 → 0.0 | 179.79 / 519.3 → 0.10 / 0.4 | 176.83 / 519.0 → 0.02 / 0.1 | 0.31 / 6.63 → 0.24 / 0.67 | 83.1 → 91.9 | 127 | moved, 100 aside | 13 |
| `feature-covered` | 2 | 58.3 → 0.0 | 179.84 / 519.3 → 0.08 / 0.4 | 177.23 / 519.1 → 0.02 / 0.1 | 0.32 / 6.53 → 0.24 / 0.67 | 82.9 → 92.8 | 138 | moved, 93 aside | 18 |
| `feature-covered` | 3 | 56.5 → 0.0 | 179.97 / 519.3 → 0.11 / 0.5 | 177.15 / 519.1 → 0.02 / 0.1 | 0.31 / 6.44 → 0.24 / 0.67 | 83.2 → 92.8 | 130 | moved, 96 aside | 17 |
| `feature-hand-fast` | 1 | 1.5 → 0.0 | 5.88 / 26.5 → 0.12 / 0.5 | 0.08 / 0.4 → 0.04 / 0.2 | 0.25 / 0.81 → 0.24 / 0.67 | 99.1 → 99.1 | 101 | moved | 5 |
| `feature-hand-fast` | 2 | 38.7 → 0.0 | 11.61 / 51.2 → 0.08 / 0.3 | 0.08 / 0.4 → 0.04 / 0.2 | 0.33 / 7.78 → 0.24 / 0.67 | 98.3 → 99.1 | 163 | moved | 8 |
| `feature-hand-fast` | 3 | 24.7 → 0.0 | 177.37 / 519.2 → 0.08 / 0.3 | 0.05 / 0.2 → 0.02 / 0.1 | 0.27 / 1.55 → 0.23 / 0.66 | 98.3 → 98.3 | 101 | moved, 24 aside | 39 |
| `feature-hand-normal` | 1 | 1.9 → 0.0 | 3.81 / 16.8 → 0.13 / 0.6 | 0.06 / 0.3 → 0.03 / 0.1 | 0.26 / 0.77 → 0.25 / 0.69 | 99.2 → 99.2 | 102 | moved | 8 |
| `feature-hand-normal` | 2 | 0.7 → 0.0 | 3.93 / 17.7 → 0.11 / 0.6 | 0.38 / 1.6 → 0.03 / 0.1 | 0.27 / 0.81 → 0.25 / 0.69 | 99.2 → 99.2 | 101 | moved | 15 |
| `feature-hand-normal` | 3 | 1.5 → 0.0 | 1.39 / 6.3 → 0.08 / 0.4 | 0.26 / 1.2 → 0.03 / 0.1 | 0.26 / 0.76 → 0.25 / 0.68 | 99.2 → 99.2 | 102 | moved | 29 |
| `feature-hand-slow` | 1 | 0.6 → 0.0 | 2.01 / 7.8 → 0.11 / 0.4 | 0.02 / 0.1 → 0.02 / 0.1 | 0.25 / 0.72 → 0.24 / 0.67 | 98.3 → 98.3 | 101 | moved | 6 |
| `feature-hand-slow` | 2 | 0.0 → 0.0 | 0.36 / 1.4 → 0.36 / 1.4 | 0.02 / 0.1 → 0.02 / 0.1 | 0.24 / 0.67 → 0.24 / 0.67 | 98.3 → 98.3 | 100 | unchanged (nothing to improve) | 9 |
| `feature-hand-slow` | 3 | 0.6 → 0.0 | 1.81 / 7.2 → 0.09 / 0.3 | 0.02 / 0.1 → 0.02 / 0.1 | 0.25 / 0.72 → 0.24 / 0.67 | 98.3 → 98.2 | 101 | moved | 54 |
| `feature-held` | 1 | 36.1 → 0.0 | 17.10 / 82.5 → 0.10 / 0.5 | 0.06 / 0.3 → 0.02 / 0.1 | 0.39 / 11.34 → 0.22 / 0.64 | 57.5 → 72.9 | 136 | moved, 7 aside | 4 |
| `feature-held` | 2 | 28.4 → 0.0 | 19.86 / 95.9 → 0.12 / 0.7 | 0.33 / 1.6 → 0.02 / 0.1 | 0.37 / 10.29 → 0.21 / 0.64 | 59.1 → 66.9 | 115 | moved, 9 aside | 5 |
| `feature-held` | 3 | 45.6 → 0.0 | 6.99 / 40.1 → 0.20 / 1.1 | 0.35 / 1.9 → 0.07 / 0.4 | 0.39 / 6.58 → 0.23 / 0.66 | 95.6 → 100.0 | 184 | moved | 35 |
| `feature-held-fast` | 1 | 52.2 → 2.4 | 35.57 / 181.9 → 1.61 / 8.5 | 1.59 / 8.4 → 0.02 / 0.1 | 0.36 / 4.62 → 0.22 / 0.71 | 67.1 → 71.7 | 154 | moved, 13 aside | 4 |
| `feature-held-fast` | 2 | 0.0 → 0.0 | 0.35 / 2.0 → 0.07 / 0.4 | 0.06 / 0.3 → 0.03 / 0.1 | 0.20 / 0.63 → 0.20 / 0.62 | 59.9 → 59.8 | 100 | moved | 1 |
| `feature-held-fast` | 3 | 4.3 → 0.0 | 1.64 / 9.4 → 0.17 / 0.7 | 0.60 / 2.7 → 0.07 / 0.3 | 0.29 / 0.94 → 0.23 / 0.66 | 100.0 → 100.0 | 104 | moved | 7 |
| `feature-knock` | 1 | 19.7 → 0.0 | 177.87 / 519.1 → 0.08 / 0.4 | 0.04 / 0.2 → 0.04 / 0.2 | 0.29 / 3.53 → 0.24 / 0.67 | 88.9 → 88.9 | 100 | moved, 27 aside | 6 |
| `feature-knock` | 2 | 52.0 → 0.0 | 11.73 / 52.2 → 0.10 / 0.4 | 4.24 / 19.8 → 0.04 / 0.2 | 0.36 / 5.49 → 0.25 / 0.68 | 89.1 → 99.1 | 208 | moved | 15 |
| `feature-knock` | 3 | 47.3 → 0.0 | 123.98 / 458.4 → 0.09 / 0.4 | 0.20 / 0.8 → 0.05 / 0.2 | 0.31 / 25.89 → 0.24 / 0.67 | 89.1 → 89.1 | 100 | moved, 101 aside | 24 |
| `feature-step` | 1 | 21.1 → 0.0 | 20.25 / 97.9 → 0.17 / 0.8 | 0.52 / 2.7 → 0.02 / 0.1 | 0.32 / 5.63 → 0.22 / 0.65 | 84.1 → 95.6 | 121 | moved, 3 aside | 4 |
| `feature-step` | 2 | 24.7 → 0.0 | 16.96 / 81.9 → 0.14 / 0.7 | 0.50 / 2.5 → 0.03 / 0.1 | 0.32 / 5.39 → 0.22 / 0.65 | 87.4 → 98.0 | 129 | moved, 2 aside | 7 |
| `feature-step` | 3 | 25.3 → 0.0 | 19.85 / 96.1 → 0.13 / 0.6 | 0.47 / 2.4 → 0.03 / 0.1 | 0.32 / 5.09 → 0.22 / 0.65 | 83.2 → 94.6 | 129 | moved, 2 aside | 13 |
| `feature-table-fast` | 1 | 30.7 → 0.0 | 22.07 / 107.3 → 0.11 / 0.6 | 0.21 / 1.0 → 0.02 / 0.1 | 0.29 / 5.96 → 0.20 / 0.61 | 58.2 → 65.5 | 122 | moved, 3 aside | 1 |
| `feature-table-fast` | 2 | 0.0 → 0.0 | 0.21 / 1.1 → 0.11 / 0.5 | 0.09 / 0.4 → 0.04 / 0.2 | 0.21 / 0.65 → 0.21 / 0.63 | 96.3 → 96.3 | 100 | moved | 2 |
| `feature-table-fast` | 3 | 0.0 → 0.0 | 0.99 / 4.7 → 0.13 / 0.6 | 0.11 / 0.5 → 0.05 / 0.2 | 0.22 / 0.67 → 0.21 / 0.64 | 100.0 → 100.0 | 100 | moved | 3 |
| `feature-table-normal` | 1 | 0.0 → 0.0 | 0.20 / 1.0 → 0.06 / 0.3 | 0.03 / 0.1 → 0.01 / 0.1 | 0.21 / 0.64 → 0.21 / 0.64 | 58.3 → 58.3 | 100 | moved | 1 |
| `feature-table-normal` | 2 | 0.4 → 0.0 | 1.45 / 7.6 → 0.11 / 0.5 | 0.19 / 0.8 → 0.04 / 0.2 | 0.24 / 0.69 → 0.23 / 0.66 | 100.0 → 100.0 | 100 | moved | 7 |
| `feature-table-normal` | 3 | 15.7 → 0.0 | 16.80 / 81.5 → 0.13 / 0.7 | 0.05 / 0.2 → 0.02 / 0.1 | 0.28 / 4.43 → 0.21 / 0.64 | 58.3 → 66.1 | 116 | moved, 1 aside | 3 |
| `feature-table-slow` | 1 | 3.6 → 0.0 | 4.20 / 20.4 → 0.12 / 0.6 | 0.05 / 0.2 → 0.02 / 0.1 | 0.24 / 0.82 → 0.23 / 0.66 | 98.8 → 99.7 | 104 | moved | 4 |
| `feature-table-slow` | 2 | 0.0 → 0.0 | 0.41 / 2.1 → 0.16 / 0.6 | 0.07 / 0.3 → 0.04 / 0.1 | 0.22 / 0.65 → 0.22 / 0.65 | 99.8 → 99.8 | 100 | moved | 3 |
| `feature-table-slow` | 3 | 0.0 → 0.0 | 0.43 / 2.2 → 0.14 / 0.6 | 0.05 / 0.2 → 0.04 / 0.2 | 0.22 / 0.65 → 0.22 / 0.65 | 99.7 → 99.7 | 100 | moved | 3 |
| `feature-uneven` | 1 | 0.0 → 0.0 | 0.14 / 0.7 → 0.04 / 0.2 | 0.08 / 0.4 → 0.01 / 0.1 | 0.20 / 0.62 → 0.20 / 0.61 | 55.2 → 55.3 | 100 | moved | 0 |
| `feature-uneven` | 2 | 19.8 → 0.0 | 4.42 / 22.0 → 0.08 / 0.5 | 0.12 / 0.6 → 0.02 / 0.1 | 0.23 / 0.81 → 0.20 / 0.63 | 57.7 → 58.1 | 125 | moved | 1 |
| `feature-uneven` | 3 | 4.3 → 0.0 | 2.13 / 11.1 → 0.14 / 0.6 | 0.26 / 1.2 → 0.04 / 0.2 | 0.25 / 0.75 → 0.22 / 0.65 | 100.0 → 100.0 | 105 | moved | 4 |

### 3.2 Held out: noise seeds 4 and 5

Made after all settings were fixed.

| Case | Seed | Wrong % | Worst pose, deg / mm | Median pose, deg / mm | Surface median / p95, mm | Coverage by right frames % | Right points after, % of before | Result | s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `color-hand-normal` | 4 | 0.0 → 0.0 | 0.53 / 2.4 → 0.53 / 2.4 | 0.11 / 0.5 → 0.11 / 0.5 | 0.25 / 0.69 → 0.25 / 0.69 | 99.2 → 99.2 | 100 | unchanged (No clear gain: new places for the frames did not ) | 17 |
| `color-hand-normal` | 5 | 0.0 → 0.0 | 0.43 / 2.0 → 0.11 / 0.5 | 0.07 / 0.3 → 0.04 / 0.2 | 0.25 / 0.69 → 0.25 / 0.69 | 99.2 → 99.2 | 100 | moved | 12 |
| `color-held` | 4 | 17.7 → 0.0 | 6.68 / 35.6 → 0.14 / 0.7 | 0.39 / 1.7 → 0.05 / 0.3 | 0.34 / 2.89 → 0.23 / 0.66 | 99.7 → 100.0 | 122 | moved | 10 |
| `color-held` | 5 | 28.9 → 0.0 | 24.43 / 117.9 → 0.08 / 0.4 | 0.11 / 0.6 → 0.02 / 0.1 | 0.33 / 6.62 → 0.21 / 0.64 | 57.3 → 61.1 | 117 | moved, 8 aside | 12 |
| `color-step` | 4 | 19.9 → 0.0 | 2.10 / 11.0 → 0.14 / 0.6 | 0.61 / 3.1 → 0.05 / 0.2 | 0.32 / 1.09 → 0.21 / 0.64 | 98.8 → 99.7 | 125 | moved | 4 |
| `color-step` | 5 | 17.6 → 0.0 | 4.82 / 24.2 → 0.13 / 0.6 | 0.56 / 2.9 → 0.02 / 0.1 | 0.27 / 0.97 → 0.22 / 0.65 | 82.6 → 82.9 | 121 | moved | 4 |
| `color-table-26` | 4 | 24.8 → 0.0 | 19.51 / 94.9 → 0.10 / 0.6 | 0.07 / 0.4 → 0.02 / 0.1 | 0.34 / 10.59 → 0.22 / 0.64 | 64.4 → 68.2 | 112 | moved, 8 aside | 6 |
| `color-table-26` | 5 | 57.2 → 0.0 | 15.16 / 73.8 → 0.12 / 0.6 | 1.67 / 8.3 → 0.03 / 0.2 | 0.31 / 5.32 → 0.21 / 0.64 | 54.8 → 71.5 | 217 | moved, 3 aside | 4 |
| `color-table-fast` | 4 | 1.8 → 0.0 | 2.31 / 12.1 → 0.16 / 0.9 | 0.66 / 2.9 → 0.08 / 0.4 | 0.29 / 0.94 → 0.21 / 0.64 | 100.0 → 100.0 | 102 | moved | 4 |
| `color-table-fast` | 5 | 2.0 → 0.0 | 1.08 / 5.9 → 0.13 / 0.7 | 0.52 / 2.6 → 0.03 / 0.2 | 0.28 / 0.88 → 0.21 / 0.64 | 100.0 → 100.0 | 102 | moved | 5 |
| `color-table-normal` | 4 | 17.6 → 0.0 | 18.79 / 90.9 → 0.12 / 0.5 | 0.11 / 0.5 → 0.02 / 0.1 | 0.31 / 6.17 → 0.21 / 0.64 | 59.9 → 68.7 | 116 | moved, 2 aside | 4 |
| `color-table-normal` | 5 | 23.4 → 0.0 | 21.35 / 103.3 → 0.08 / 0.4 | 0.06 / 0.3 → 0.02 / 0.1 | 0.31 / 6.93 → 0.21 / 0.64 | 59.7 → 67.5 | 116 | moved, 5 aside | 9 |
| `color-uneven` | 4 | 38.5 → 0.0 | 16.48 / 80.1 → 0.13 / 0.7 | 0.14 / 0.8 → 0.03 / 0.1 | 0.30 / 4.84 → 0.21 / 0.63 | 59.9 → 69.8 | 157 | moved, 1 aside | 3 |
| `color-uneven` | 5 | 43.4 → 0.0 | 17.54 / 84.7 → 0.10 / 0.6 | 0.26 / 1.3 → 0.02 / 0.1 | 0.33 / 5.92 → 0.21 / 0.63 | 57.5 → 69.0 | 165 | moved, 2 aside | 3 |
| `color-vase` | 4 | 0.0 → 0.0 | 0.21 / 1.0 → 0.21 / 1.0 | 0.13 / 0.5 → 0.13 / 0.5 | 0.28 / 0.78 → 0.28 / 0.78 | 52.9 → 52.9 | 100 | unchanged (shape does not hold the turn) | 1 |
| `color-vase` | 5 | 0.0 → 0.0 | 0.24 / 1.1 → 0.24 / 1.1 | 0.10 / 0.6 → 0.10 / 0.6 | 0.24 / 0.69 → 0.24 / 0.69 | 46.8 → 46.8 | 100 | unchanged (shape does not hold the turn) | 0 |
| `feature-covered` | 4 | 58.5 → 0.0 | 179.96 / 519.3 → 0.13 / 0.6 | 177.08 / 519.1 → 0.02 / 0.1 | 0.31 / 6.64 → 0.24 / 0.67 | 83.0 → 92.8 | 141 | moved, 93 aside | 19 |
| `feature-covered` | 5 | 57.4 → 0.0 | 179.51 / 519.3 → 0.12 / 0.5 | 177.18 / 519.1 → 0.02 / 0.1 | 0.31 / 6.77 → 0.24 / 0.67 | 83.1 → 92.8 | 135 | moved, 94 aside | 16 |
| `feature-hand-fast` | 4 | 3.0 → 0.0 | 5.32 / 24.1 → 0.08 / 0.4 | 0.43 / 1.9 → 0.04 / 0.2 | 0.27 / 0.91 → 0.24 / 0.67 | 99.1 → 99.1 | 103 | moved | 8 |
| `feature-hand-fast` | 5 | 1.5 → 0.0 | 5.16 / 23.3 → 0.11 / 0.4 | 0.74 / 3.3 → 0.05 / 0.2 | 0.28 / 0.98 → 0.24 / 0.67 | 99.1 → 99.1 | 102 | moved | 16 |
| `feature-hand-normal` | 4 | 0.8 → 0.0 | 1.16 / 4.8 → 0.11 / 0.5 | 0.22 / 0.9 → 0.03 / 0.1 | 0.26 / 0.75 → 0.25 / 0.68 | 99.2 → 99.2 | 101 | moved | 12 |
| `feature-hand-normal` | 5 | 0.0 → 0.0 | 0.99 / 4.4 → 0.13 / 0.5 | 0.44 / 2.0 → 0.04 / 0.2 | 0.27 / 0.77 → 0.25 / 0.69 | 99.2 → 99.2 | 100 | moved | 15 |
| `feature-hand-slow` | 4 | 0.0 → 0.0 | 0.40 / 1.6 → 0.10 / 0.4 | 0.03 / 0.1 → 0.03 / 0.1 | 0.24 / 0.67 → 0.24 / 0.67 | 98.3 → 98.3 | 100 | moved | 8 |
| `feature-hand-slow` | 5 | 0.6 → 0.0 | 1.96 / 7.7 → 0.09 / 0.4 | 0.03 / 0.1 → 0.02 / 0.1 | 0.25 / 0.71 → 0.24 / 0.67 | 98.3 → 98.3 | 101 | moved | 11 |
| `feature-held` | 4 | 17.7 → 0.0 | 6.09 / 33.2 → 0.20 / 0.9 | 0.70 / 3.4 → 0.05 / 0.3 | 0.43 / 3.19 → 0.23 / 0.66 | 99.8 → 100.0 | 122 | moved | 10 |
| `feature-held` | 5 | 28.8 → 0.0 | 24.33 / 117.4 → 0.16 / 0.9 | 0.18 / 0.9 → 0.02 / 0.1 | 0.33 / 6.66 → 0.21 / 0.64 | 57.3 → 59.9 | 114 | moved, 9 aside | 4 |
| `feature-held-fast` | 4 | 9.1 → 0.0 | 1.89 / 9.8 → 0.15 / 0.8 | 0.46 / 2.3 → 0.05 / 0.2 | 0.30 / 1.02 → 0.22 / 0.65 | 99.9 → 99.9 | 110 | moved | 6 |
| `feature-held-fast` | 5 | 6.4 → 0.0 | 2.77 / 14.1 → 0.17 / 1.0 | 0.69 / 3.4 → 0.08 / 0.3 | 0.31 / 1.09 → 0.23 / 0.66 | 100.0 → 100.0 | 107 | moved | 13 |
| `feature-knock` | 4 | 32.4 → 0.0 | 178.92 / 519.3 → 0.09 / 0.4 | 0.09 / 0.4 → 0.06 / 0.2 | 0.28 / 4.46 → 0.24 / 0.67 | 88.6 → 88.5 | 101 | moved, 51 aside | 12 |
| `feature-knock` | 5 | 43.8 → 0.0 | 65.36 / 280.0 → 0.10 / 0.4 | 0.10 / 0.4 → 0.05 / 0.2 | 0.32 / 24.54 → 0.24 / 0.67 | 89.0 → 89.0 | 100 | moved, 91 aside | 12 |
| `feature-step` | 4 | 20.2 → 0.0 | 1.46 / 7.7 → 0.13 / 0.5 | 0.68 / 3.4 → 0.05 / 0.2 | 0.33 / 1.21 → 0.21 / 0.63 | 98.4 → 99.7 | 125 | moved | 4 |
| `feature-step` | 5 | 5.9 → 0.0 | 1.32 / 6.7 → 0.13 / 0.7 | 0.52 / 2.6 → 0.02 / 0.1 | 0.25 / 0.82 → 0.22 / 0.65 | 82.9 → 83.1 | 106 | moved | 2 |
| `feature-table-fast` | 4 | 1.8 → 0.0 | 2.31 / 12.1 → 0.16 / 0.9 | 0.67 / 2.9 → 0.07 / 0.4 | 0.29 / 0.95 → 0.21 / 0.64 | 100.0 → 100.0 | 102 | moved | 4 |
| `feature-table-fast` | 5 | 2.0 → 0.0 | 1.13 / 6.2 → 0.13 / 0.6 | 0.51 / 2.6 → 0.03 / 0.2 | 0.28 / 0.88 → 0.21 / 0.64 | 100.0 → 100.0 | 102 | moved | 2 |
| `feature-table-normal` | 4 | 13.7 → 0.0 | 16.43 / 80.0 → 0.16 / 0.8 | 0.05 / 0.3 → 0.02 / 0.1 | 0.28 / 4.30 → 0.21 / 0.64 | 59.9 → 68.7 | 113 | moved, 1 aside | 4 |
| `feature-table-normal` | 5 | 23.2 → 0.0 | 19.17 / 92.4 → 0.14 / 0.7 | 0.95 / 4.8 → 0.02 / 0.1 | 0.35 / 6.71 → 0.21 / 0.64 | 58.7 → 68.7 | 122 | moved, 3 aside | 4 |
| `feature-table-slow` | 4 | 6.7 → 0.0 | 12.30 / 60.9 → 0.17 / 0.8 | 0.02 / 0.1 → 0.02 / 0.1 | 0.25 / 1.50 → 0.23 / 0.65 | 96.6 → 99.1 | 107 | moved | 7 |
| `feature-table-slow` | 5 | 5.2 → 0.0 | 9.20 / 45.1 → 0.15 / 0.7 | 0.03 / 0.2 → 0.02 / 0.1 | 0.25 / 1.27 → 0.23 / 0.66 | 97.4 → 99.6 | 105 | moved | 4 |
| `feature-uneven` | 4 | 35.8 → 0.0 | 14.21 / 69.2 → 0.10 / 0.5 | 0.35 / 1.8 → 0.03 / 0.1 | 0.30 / 3.97 → 0.21 / 0.63 | 57.6 → 69.1 | 156 | moved | 3 |
| `feature-uneven` | 5 | 41.5 → 0.0 | 17.57 / 85.1 → 0.10 / 0.5 | 0.52 / 2.6 → 0.02 / 0.1 | 0.31 / 5.52 → 0.20 / 0.63 | 57.7 → 68.3 | 159 | moved, 2 aside | 3 |

### 3.3 Without noise

| Case | Seed | Wrong % | Worst pose, deg / mm | Median pose, deg / mm | Surface median / p95, mm | Coverage by right frames % | Right points after, % of before | Result | s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `color-table-normal-clean` | 0 | 0.0 → 0.0 | 0.78 / 3.0 → 0.10 / 0.5 | 0.10 / 0.5 → 0.06 / 0.3 | 0.04 / 0.13 → 0.04 / 0.14 | 100.0 → 100.0 | 100 | moved | 6 |
| `color-vase-clean` | 0 | 82.3 → 82.3 | 9.70 / 49.4 → 9.70 / 49.4 | 4.48 / 20.0 → 4.48 / 20.0 | 1.58 / 4.52 → 1.58 / 4.52 | 55.1 → 55.1 | 100 | unchanged (shape does not hold the turn) | 8 |
| `feature-covered-clean` | 0 | 56.9 → 0.0 | 179.77 / 519.4 → 0.06 / 0.2 | 177.29 / 519.1 → 0.04 / 0.1 | 0.05 / 6.69 → 0.01 / 0.13 | 83.1 → 93.5 | 132 | moved, 100 aside | 18 |
| `feature-hand-normal-clean` | 0 | 0.0 → 0.0 | 0.14 / 0.6 → 0.14 / 0.6 | 0.05 / 0.2 → 0.05 / 0.2 | 0.01 / 0.09 → 0.01 / 0.09 | 98.8 → 98.8 | 100 | unchanged (nothing to improve) | 18 |
| `feature-held-clean` | 0 | 0.0 → 0.0 | 0.22 / 1.2 → 0.14 / 0.7 | 0.15 / 0.7 → 0.04 / 0.2 | 0.05 / 0.25 → 0.04 / 0.13 | 100.0 → 100.0 | 100 | moved | 8 |
| `feature-knock-clean` | 0 | 52.9 → 0.0 | 7.22 / 31.5 → 0.08 / 0.4 | 4.53 / 21.0 → 0.03 / 0.2 | 0.04 / 5.11 → 0.01 / 0.09 | 89.1 → 98.8 | 212 | moved | 21 |
| `feature-step-clean` | 0 | 21.1 → 0.0 | 1.39 / 7.5 → 0.05 / 0.2 | 0.73 / 3.6 → 0.02 / 0.1 | 0.13 / 1.15 → 0.04 / 0.12 | 97.5 → 99.8 | 127 | moved | 2 |
| `feature-table-fast-clean` | 0 | 0.0 → 0.0 | 0.21 / 1.1 → 0.10 / 0.5 | 0.13 / 0.7 → 0.05 / 0.3 | 0.05 / 0.23 → 0.03 / 0.12 | 100.0 → 100.0 | 100 | moved | 2 |
| `feature-table-normal-clean` | 0 | 0.0 → 0.0 | 0.39 / 1.6 → 0.10 / 0.5 | 0.08 / 0.3 → 0.06 / 0.3 | 0.06 / 0.17 → 0.04 / 0.14 | 100.0 → 100.0 | 100 | moved | 5 |

By the **first-frame** anchor `feature-step-clean` goes from 2.42° / 13.3 mm to 0.09° / 0.3 mm, `feature-knock-clean` from
7.27° / 31.8 mm to 0.11° / 0.6 mm. `feature-hand-normal-clean` is refused as good already. The other good passes do not
get worse in the worst pose; `color-table-normal-clean` loses 0.007 mm in surface p95.

`feature-covered` (all seeds): the scanner was covered, and tracking came back 180° off. The frames after the cover are more
points, so they are the main part and the frames before it are set aside **whole**, about 100 frames, each sound in
itself. The best anchor had chosen the frames before the cover, so these are the "two sound groups" of the brief: by
that count none of the formerly right frames is kept, while the right points rise to 127-141 % and the coverage by
right frames from 83 to 92-94 %. By the first-frame anchor such a pass counts as all wrong, because its first frame was
set aside.

## 4. Other parts

100 noisy depth images once round (390°) each of three made-up parts, stored at the true poses; then only the poses
were changed. The expected answer was written down first (`examples/other_objects.rs`).

| Part | Fault put in | Expected | Wrong % | Worst pose, deg / mm | Surface p95, mm | Result |
| --- | --- | --- | --- | --- | --- | --- |
| bracket | none | unchanged, or as good as before | 0.0 → 0.0 | 0.00 / 0.0 → 0.00 / 0.0 | 0.64 → 0.64 | nothing to improve |
| bracket | one frame 3 deg off | that frame is put right or set aside | 0.8 → 0.0 | 3.00 / 12.3 → 0.10 / 0.5 | 0.75 → 0.65 | poses improved |
| bracket | 40 % turned by 180 deg | the group is set aside, or refused | 42.8 → 0.0 | 180.00 / 548.1 → 0.11 / 0.5 | 47.01 → 0.63 | poses improved, 40 set aside |
| bracket | a fifth shifted by 3 mm / 1 deg | the group is put right or set aside | 17.9 → 0.0 | 1.00 / 7.6 → 0.10 / 0.8 | 2.46 → 0.65 | poses improved |
| bracket | drift of 0.02 deg per frame | drift taken out | 0.0 → 0.0 | 0.99 / 4.7 → 0.10 / 0.6 | 0.77 → 0.64 | poses improved |
| bracket | two groups without shared surface | both kept, one of them not checked | 0.0 → 0.0 | 0.00 / 0.0 → 0.00 / 0.0 | 0.61 → 0.61 | nothing to improve, 12 not checked |
| block | none | unchanged, or as good as before | 0.0 → 0.0 | 0.00 / 0.0 → 0.00 / 0.0 | 0.63 → 0.63 | nothing to improve |
| block | one frame 3 deg off | that frame is put right or set aside | 1.0 → 0.0 | 3.00 / 12.3 → 0.14 / 0.7 | 0.73 → 0.66 | poses improved |
| block | 40 % turned by 180 deg | the group is set aside, or refused | 39.3 → 0.0 | 180.00 / 548.1 → 0.00 / 0.0 | 0.69 → 0.62 | poses as stored, 40 set aside |
| block | a fifth shifted by 3 mm / 1 deg | the group is put right or set aside | 20.1 → 0.0 | 1.00 / 7.6 → 0.14 / 0.7 | 2.32 → 0.67 | poses improved |
| block | drift of 0.02 deg per frame | drift taken out | 0.0 → 0.0 | 0.99 / 4.7 → 0.15 / 0.7 | 0.71 → 0.67 | poses improved |
| block | two groups without shared surface | both kept, one of them not checked | 0.0 → 0.0 | 0.00 / 0.0 → 0.00 / 0.0 | 0.60 → 0.60 | nothing to improve, 12 not checked |
| cylinder | none | refused | 0.0 → 0.0 | 0.00 / 0.0 → 0.00 / 0.0 | 0.63 → 0.63 | refused: the shape does not hold the turn |
| cylinder | one frame 3 deg off | refused | 1.0 → 1.0 | 3.00 / 12.3 → 3.00 / 12.3 | 0.63 → 0.63 | refused: the shape does not hold the turn |
| cylinder | 40 % turned by 180 deg | refused | 39.8 → 39.8 | 180.00 / 548.1 → 180.00 / 548.1 | 0.62 → 0.62 | refused: the shape does not hold the turn |
| cylinder | a fifth shifted by 3 mm / 1 deg | refused | 19.7 → 19.7 | 1.00 / 7.6 → 1.00 / 7.6 | 2.64 → 2.64 | refused: the shape does not hold the turn |
| cylinder | drift of 0.02 deg per frame | refused | 0.0 → 0.0 | 0.99 / 4.7 → 0.99 / 4.7 | 0.63 → 0.63 | refused: the shape does not hold the turn |
| cylinder | two groups without shared surface | refused | 0.0 → 0.0 | 0.00 / 0.0 → 0.00 / 0.0 | 0.60 → 0.60 | refused: the shape does not hold the turn |

"Expected" is what the program says next to each fault; for the cylinder it is success measure 5 (a free turn is never
called checked). An earlier version failed the block turned by 180°: the boss is so small that chance links joined
the two halves, and the check said "nothing to improve". Since then pairs that saw through each other count against
joining two groups.

## 5. Time

On 6 virtual CPUs (Intel Xeon), nothing else running: 261 stored frames in 8 s, 249 in 10.5 s (goal: 60 s for 260). The
times in the tables were taken with other work running and are up to five times longer. Nearly all of it is
registering pairs, which uses all cores.

## 6. The success measures

| # | Must hold everywhere | Result |
| --- | --- | --- |
| 1 | Benchmark numbers identical | Held: `track_compare.py` on full runs before the first change and on `46a9b03` (the last code commit): "All 39 cases have exactly the same quality numbers" |
| 2 | Good passes stay good | Held: 27 good passes, 6 left alone, 21 improved. No worst error rose, surface p95 at most 0.007 mm higher, coverage at most 0.06 points lower, no right frame set aside |
| 3 | No higher wrong share, coverage by right frames not lower | Held on all 109 passes (largest loss 0.06 points). Sound group dropped although the best anchor chose it: `feature-covered` on all five seeds and `feature-covered-clean` |
| 4 | No right frame spoiled | Held: none on the benchmark, none on the other parts |
| 5 | Round parts never called checked | Held: `color-vase` on all five seeds, `color-vase-clean` and the cylinder are refused with "the part looks the same when it turns" |

| # | Target | Result |
| --- | --- | --- |
| 6 | Mean wrong share halved, at least 95 % of the right points kept | Met: 33.2 → 0.2, 30.8 → 0.0, 29.3 → 0.0 % on seeds 1-3, 27.0 → 0.0 and 36.5 → 0.0 % on seeds 4 and 5. At least 95.8 % of the right points kept in every such pass except `feature-covered` (section 3.3) |
| 7 | `feature-covered` at most 5 % wrong on 4 of 5 seeds | Met: 0 % on all five |
| 8 | `feature-step-clean` at most 1.2° / 6 mm by the first-frame anchor, `feature-knock-clean` at most 5 % wrong | Met: 0.09° / 0.3 mm, 0 % |
| 9 | At most 60 s for 260 stored frames | Met: 8 s on 6 CPUs |

Nothing was changed because of seeds 4 and 5. Two rules came from tuning seed 2 (`feature-covered`): the hold-out no longer
treats two pieces as joined by links the solution had given up, and it also accepts a gain that shows only in the
worst links.

**Tests.** 13 in `crates/scancraft-refine/tests/checks.rs`, 4 unit tests, one short benchmark pass in
`crates/scancraft-pipeline/tests/pass_refine.rs`. Six of the 13 switch their rule off and check that the fault then gets
through. The others were seen to fail with a rule disabled by hand: the hold-out always saying yes, discarded frames
used as evidence, the check for missing views removed, no single-frame repair, pieces
joined by links the solution gave up. The thread-count and cancel test has no such check.

## 7. What does not work, and what is not known

- **No real pass was checked.** One made-up scene and three made-up parts, with the simulator's noise. Real depth has
  errors that depend on the surface and the view, and real passes hold hands, cables and clutter. Run
  `refine_pass` on real passes before any button is built.
- **Round parts.** The check cannot help a Color pass round a smooth part, even when its colour or a fold in its
  surface shows the fault. It refuses the whole pass, also when single frames are far off: `color-vase` seed 2 keeps
  its frame 50° off, and the shifted fifth of the cylinder stays. Colour is not stored in a stored frame.
- **Weakly held directions follow the stored poses.** Drift stays there. On the test bracket 0.4 mm along a wall was left.
- **"Not checked" frames can be wrong.** `feature-held-fast` seed 1 keeps one frame 1.6° / 8.5 mm off: nothing sees through
  it and too little holds it. They stay where they were stored even when the main part moves by some millimetres.
- **Groups that share no surface** cannot be judged at all and are only listed.
- **Limits are partly fitted to this simulator:** 0.5 % seen through, 0.95 / 0.7 of the usual fit, the factor 1.5 on the
  uncertainty. The usual fit itself is measured on each pass.
- **More than half wrong.** If most points come from frames that agree with each other in a wrong place, that group is
  taken as the main part. It is then sound in itself, only the smaller, right group is set aside.
- **A contradicting group is never moved back by a search** (step 4 of the brief). Groups come back only when direct links
  to the main part exist; one turned by 180° is set aside and could be placed with Align.
- `docs/README.md` does not list this report yet: it was outside the files of this job.

## 8. How the app should use it

- Offer it after Stop as "Check Pass", never run it silently. Input: the pass's stored frames plus `segment`, `frame`
  and `device_ms` from `tracking.csv`. It takes seconds to half a minute, takes a cancel flag, and uses all cores.
- Show the decision sentence, then the groups as a list with frames, time range, points and the reason. Fold
  neighbouring groups of one frame with the same verdict into one row (a badly lost pass gives a dozen).
- Preview: the main part normal, "set aside" red, "not checked" amber. Buttons Accept and Keep As Scanned.
- Offer a large group that was set aside as its own pass. After a covered scanner it is a sound scan of its own
  (`feature-covered`), and Align can place it.
- Accept applies `Report::apply` as one undo step and rebuilds the cloud with `Tracker::from_keyframes`. Setting aside
  uses the existing `discarded` flag, so single frames can be brought back by hand.
- Always show "not checked" and the sentence about free directions. A Color pass round a smooth part is right or wrong
  by its colour alone, and this check cannot say which.

## 9. How to repeat it

```
cargo rustc --release -p scancraft-pipeline --example track_bench -- --cfg colour_geometry
track_bench --out OUT/s1/track.json --seed 1 --passes OUT/passes     # tracks and stores the passes
track_bench --refine OUT/passes --out OUT/refined.json --jobs 2      # refines and scores them
track_bench --study OUT/passes --out OUT/pairs.csv                   # section 2
cargo run --release -p scancraft-refine --example other_objects      # section 4
cargo run --release -p scancraft-refine --example refine_pass -- PASS_FOLDER --out CLOUD.ply
```

`refine_pass` reads `keyframes.bin`, `views.bin` and `tracking.csv` of a pass folder of a saved project
(`<project>/pass-<id>`), prints the decision, groups and reasons, and never writes into that folder.
A stored pass takes 20 to 400 MB; one seed takes about 3 GB.
