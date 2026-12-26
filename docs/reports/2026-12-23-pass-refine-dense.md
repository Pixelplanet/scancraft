# Checking and refining a finished Feature or Color pass

2026-12-23, reworked after a review on 2026-12-24 (section 10) · branch `agent/j-20261222-212535-cbdf` · base
`46057e8` (`dev`) · simulator and made-up parts only, no scanner, no real pass

New library `crates/scancraft-refine`, called from nowhere in the app yet. It looks at the stored frames of a pass
after Stop, sets aside groups of frames that contradict the rest, takes drift out, and refuses with a plain reason
when it cannot be sure.

**Result.** On all 124 benchmark passes no accepted pass got worse by any measure in section 6. On the passes that start
with at least 10 % of their points in the wrong place, the share falls from 27-44 % to 0-1.4 %. The round vase is always
refused. All of this is simulated. Whether the owner's own passes behave the same has to be seen on them (section 9).

| Seed | Measured on | Cases with at least 10 % wrong before (without `color-vase`) | Mean wrong % | Most left in one of them % | Good passes | of them left alone |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | `bcf9d86`, `held` cases on `06dbc38` | 10 | 33.2 → 0.2 | 2.1 | 5 | 5 |
| 2 (15 of 20 cases) | `06dbc38` | 9 | 32.0 → 1.4 | 6.3 | 4 | 3 |
| 3 | `1766f58` | 10 | 29.3 → 0.0 | 0.0 | 4 | 2 |
| 4 (held out) | `1766f58` | 11 | 27.0 → 0.0 | 0.0 | 2 | 2 |
| 5 (held out) | `1766f58` | 10 | 36.5 → 0.2 | 2.3 | 2 | 1 |
| 6 (held out, new) | `06dbc38` | 7 | 38.3 → 0.7 | 4.7 | 5 | 2 |
| 0 (no noise) | `1766f58` | 3 | 43.6 → 0.0 | 0.0 | 5 | 5 |

The right points kept are at least 100 % in every one of these cases. `06dbc38` is the final code. The two commits
after `1766f58` that changed results only decide what happens to groups that nothing links; there was no time to
repeat every seed. On `06dbc38` seed 2 has no result for `color-vase`, `feature-hand-slow`, `feature-held-fast`,
`feature-table-slow` and `feature-uneven`: the run that stores the passes was cut off.

## 1. What it does

1. **Compare pairs of frames directly.** Neighbours (1, 2, 4 and 8 stored frames on) and up to six partners farther
   away, all of which share surface and look at most 50° apart. Each pair is registered point to plane in both
   directions. It counts as a *link* only if the residual is small, the overlap really finds partners, neither frame
   saw through the other's surface, and no other pose close by fits as well. A link says nothing in directions the
   shared surface does not hold (a flat face slides, a round one turns). What counts as shape is measured against the
   noise of the pair's own normals, and the other limits follow the pass's own neighbouring frames.
2. **Place all frames together** from these links. A link that does not fit the others loses its weight. The stored
   pose counts weakly, so that a chain of hardly held links cannot bend the pass. Where neighbours can slide, their
   stored step counts too, unless the surface says that the tracker jumped there. No axis, speed or smooth motion is
   assumed. Up to four more rounds compare the pairs that the last solution brought together.
3. **Prove it on hidden links.** Short blocks (5 frames) and long ones (a quarter of the pass) are left out, the rest
   is solved without them, the hidden frames are placed by one half of their links and predict the other half. Stored
   and new poses are judged with the same links and weights. No clear gain: the stored poses stay bit for bit. If at
   most one frame in eight stands wrong, only these move, each with its own proof. If no frame would move by more than
   0.8 mm on the surface, nothing is touched.
4. **Judge the other groups** against the main part as it will be. The largest group by points is the main part. A
   group that nothing links goes along with the frames it was stored against, and is set aside only if it contradicts
   the main part in every such place: the main part looked through it, or the surface both saw does not fit. Where it
   is stored it may contradict and still fit where it is carried to, but then at least 90 % of the usual overlap has
   to fit there. Without evidence it stays and is listed as "not checked".

Points are never changed, frames are only marked `discarded`, and the first frame that stands right among its neighbours
keeps its pose. A wrong first frame is moved like any other.

**It refuses when** the pass has fewer than 12 stored frames; it holds frames placed by markers or laser lines; it was
saved without `views.bin`; too few frames fit together (too little shape, or something in view did not move with the
part); the shape does not hold the scan (says whether it can turn or slide); more than half of the points would have to
go; there is nothing to improve; or the new poses did not predict hidden frames better.

## 2. Can a pair of frames be trusted?

Measured with the exact truth on every Feature and Color pass of seeds 1 and 3 (`track_bench --study`) with the noise
rule of the review. *Right pairs* were stored within 1° and 2 mm of the truth, *wrong pairs* were not. A link is
*wrong* if it is more than 1° or 2 mm off in the directions it calls held.

| | Pairs | Sound links | Wrong among the sound | Goal |
| --- | --- | --- | --- | --- |
| Right pairs, all passes | 23 662 | 23 022 (97 %) | 3 (0.01 %) | below 0.5 % |
| Wrong pairs, all passes | 3 766 | 2 265 (60 %) | 49 (1.3 % of the wrong pairs) | at most 5 % |
| Right pairs without `color-vase` | 22 552 | 21 920 | 2 (0.01 %) | |
| Wrong pairs without `color-vase` | 3 008 | 1 553 | 14 (0.5 % of the wrong pairs) | |
| `color-vase` alone, right / wrong pairs | 1 110 / 758 | 1 102 / 712 | 1 (0.1 %) / 35 (5 %) | |

- Most wrong links come from the round vase. Its surface fits almost as well when it is turned a little, so links
  alone prove nothing there. That is why the whole pass is refused when its frames can turn freely.
- A wrong pair often gives a *sound and right* link: the registration started at the wrong stored pose and still found
  the right place, because the error was a few degrees. A group turned by 180° never does.
- **Is the uncertainty honest?** Error divided by predicted error in held directions: median 0.56, 95 % below 1.73, 99
  % below 2.58 (goal: 95 % within 1.96), with one fixed factor of 1.5 on the prediction from independent points.
- **Free space and fit, summed over two blocks of 12 stored frames** (before the review, seeds 1-3). Without the vase,
  not one of 1 508 right block pairs had a single point seen through, and their fit is at least 0.74 of the usual one
  (1st percentile 0.89). Of the 244 wrong block pairs, half see through more than 7 % of the points, and 211 are told
  apart by "more than 0.4 % seen through and less than 0.9 of the usual fit" without flagging a right one. The others
  are mostly small errors that links put right. With the vase, 6 of 1 535 right block pairs are flagged.

The stop rules of this step did not apply, so the pose graph was built.

## 3. The tracking benchmark

"Wrong" is the share of points from frames more than 1° or 5 mm off. All numbers are at the **best anchor**: the frame
tie that makes the most points right, averaged once over the frames it makes right, by the same rule before and after.
"Coverage by right frames" counts only surface seen by right frames. "Right points after" compares the points of right
frames after with before; above 100 % because wrong frames were put right.

Which code each seed was measured on is in the table at the top.

### 3.1 Tuning: noise seeds 1-3

| Case | Seed | Wrong % | Worst pose, deg / mm | Median pose, deg / mm | Surface median / p95, mm | Coverage by right frames % | Right points after, % of before | Result | s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `color-hand-normal` | 1 | 0.0 → 0.0 | 0.31 / 1.4 → 0.31 / 1.4 | 0.07 / 0.3 → 0.07 / 0.3 | 0.25 / 0.69 → 0.25 / 0.69 | 99.2 → 99.2 | 100 | unchanged (nothing to improve) | 32 |
| `color-hand-normal` | 2 | 0.0 → 0.0 | 0.39 / 1.8 → 0.39 / 1.8 | 0.08 / 0.4 → 0.08 / 0.4 | 0.25 / 0.69 → 0.25 / 0.69 | 99.2 → 99.2 | 100 | unchanged (nothing to improve) | 11 |
| `color-hand-normal` | 3 | 0.0 → 0.0 | 0.30 / 1.4 → 0.30 / 1.4 | 0.06 / 0.3 → 0.06 / 0.3 | 0.25 / 0.68 → 0.25 / 0.68 | 99.2 → 99.2 | 100 | unchanged (nothing to improve) | 17 |
| `color-held` | 1 | 36.1 → 0.0 | 16.91 / 81.4 → 0.87 / 4.3 | 0.07 / 0.4 → 0.03 / 0.1 | 0.39 / 11.18 → 0.22 / 0.69 | 57.5 → 72.8 | 136 | moved, 7 aside | 13 |
| `color-held` | 2 | 30.0 → 6.3 | 19.89 / 96.0 → 2.16 / 10.5 | 0.13 / 0.7 → 0.02 / 0.1 | 0.37 / 11.05 → 0.23 / 0.83 | 59.3 → 68.8 | 121 | moved, 5 aside | 13 |
| `color-held` | 3 | 22.7 → 0.0 | 7.85 / 45.3 → 0.37 / 1.4 | 0.17 / 0.9 → 0.07 / 0.4 | 0.32 / 2.75 → 0.23 / 0.66 | 99.5 → 100.0 | 129 | moved | 20 |
| `color-step` | 1 | 29.3 → 0.0 | 20.36 / 98.7 → 0.13 / 0.7 | 0.64 / 3.2 → 0.02 / 0.1 | 0.33 / 4.91 → 0.22 / 0.65 | 84.7 → 98.4 | 142 | moved | 67 |
| `color-step` | 2 | 28.5 → 1.9 | 13.01 / 63.2 → 1.77 / 8.5 | 0.58 / 2.8 → 0.02 / 0.1 | 0.31 / 2.97 → 0.22 / 0.70 | 91.3 → 97.5 | 137 | moved | 4 |
| `color-step` | 3 | 29.0 → 0.0 | 19.73 / 95.6 → 0.12 / 0.5 | 0.44 / 2.2 → 0.03 / 0.1 | 0.32 / 5.10 → 0.22 / 0.65 | 83.2 → 96.5 | 141 | moved | 5 |
| `color-table-26` | 1 | 19.7 → 0.0 | 20.20 / 97.9 → 0.11 / 0.5 | 0.03 / 0.2 → 0.02 / 0.1 | 0.29 / 5.61 → 0.21 / 0.64 | 58.0 → 68.3 | 125 | moved | 9 |
| `color-table-26` | 2 | 12.4 → 0.0 | 20.54 / 99.8 → 0.11 / 0.5 | 0.04 / 0.2 → 0.02 / 0.1 | 0.28 / 4.73 → 0.21 / 0.64 | 57.7 → 66.3 | 114 | moved | 3 |
| `color-table-26` | 3 | 12.7 → 0.0 | 19.16 / 93.3 → 0.18 / 0.9 | 0.04 / 0.2 → 0.04 / 0.2 | 0.27 / 4.25 → 0.21 / 0.65 | 57.9 → 66.6 | 115 | moved | 4 |
| `color-table-fast` | 1 | 30.6 → 0.0 | 18.87 / 91.7 → 0.12 / 0.6 | 0.11 / 0.6 → 0.03 / 0.2 | 0.29 / 5.03 → 0.20 / 0.62 | 58.2 → 68.0 | 144 | moved | 12 |
| `color-table-fast` | 2 | 0.0 → 0.0 | 0.40 / 2.1 → 0.40 / 2.1 | 0.17 / 0.8 → 0.17 / 0.8 | 0.22 / 0.66 → 0.22 / 0.66 | 96.3 → 96.3 | 100 | unchanged (nothing to improve) | 4 |
| `color-table-fast` | 3 | 0.0 → 0.0 | 0.94 / 4.3 → 0.13 / 0.5 | 0.21 / 0.8 → 0.04 / 0.2 | 0.23 / 0.70 → 0.21 / 0.64 | 100.0 → 100.0 | 100 | moved | 3 |
| `color-table-normal` | 1 | 0.0 → 0.0 | 0.25 / 1.3 → 0.25 / 1.3 | 0.07 / 0.4 → 0.07 / 0.4 | 0.22 / 0.66 → 0.22 / 0.66 | 58.3 → 58.3 | 100 | unchanged (nothing to improve) | 5 |
| `color-table-normal` | 2 | 0.0 → 0.0 | 0.96 / 5.0 → 0.54 / 2.8 | 0.57 / 2.8 → 0.11 / 0.4 | 0.28 / 0.94 → 0.23 / 0.66 | 100.0 → 100.0 | 100 | moved | 6 |
| `color-table-normal` | 3 | 13.8 → 0.0 | 18.42 / 89.5 → 0.12 / 0.6 | 0.03 / 0.2 → 0.02 / 0.1 | 0.28 / 4.68 → 0.21 / 0.64 | 58.3 → 67.5 | 116 | moved | 4 |
| `color-uneven` | 1 | 0.0 → 0.0 | 0.10 / 0.7 → 0.10 / 0.7 | 0.03 / 0.2 → 0.03 / 0.2 | 0.20 / 0.62 → 0.20 / 0.62 | 55.2 → 55.2 | 100 | unchanged (nothing to improve) | 1 |
| `color-uneven` | 2 | 15.3 → 0.0 | 3.67 / 18.2 → 0.12 / 0.7 | 0.15 / 0.8 → 0.03 / 0.1 | 0.22 / 0.73 → 0.21 / 0.63 | 57.8 → 58.5 | 118 | moved | 1 |
| `color-uneven` | 3 | 4.4 → 0.0 | 2.15 / 11.2 → 0.14 / 0.5 | 0.40 / 1.7 → 0.04 / 0.2 | 0.27 / 0.80 → 0.22 / 0.65 | 100.0 → 100.0 | 105 | moved | 11 |
| `color-vase` | 1 | 83.5 → 83.5 | 23.40 / 117.7 → 23.40 / 117.7 | 10.14 / 47.8 → 10.14 / 47.8 | 1.09 / 3.93 → 1.09 / 3.93 | 51.0 → 51.0 | 100 | unchanged (shape does not hold the turn) | 32 |
| `color-vase` | 3 | 83.6 → 83.6 | 31.70 / 155.2 → 31.70 / 155.2 | 7.90 / 38.1 → 7.90 / 38.1 | 1.30 / 4.95 → 1.30 / 4.95 | 51.5 → 51.5 | 100 | unchanged (shape does not hold the turn) | 12 |
| `feature-covered` | 1 | 56.0 → 0.0 | 179.79 / 519.3 → 0.10 / 0.4 | 176.83 / 519.0 → 0.02 / 0.1 | 0.31 / 6.63 → 0.24 / 0.67 | 83.1 → 91.9 | 127 | moved, 100 aside | 28 |
| `feature-covered` | 2 | 58.3 → 0.0 | 179.84 / 519.3 → 0.08 / 0.4 | 177.23 / 519.1 → 0.02 / 0.1 | 0.32 / 6.53 → 0.24 / 0.67 | 82.9 → 92.8 | 138 | moved, 93 aside | 17 |
| `feature-covered` | 3 | 56.5 → 0.0 | 179.97 / 519.3 → 0.11 / 0.5 | 177.15 / 519.1 → 0.02 / 0.1 | 0.31 / 6.44 → 0.24 / 0.67 | 83.2 → 92.8 | 130 | moved, 96 aside | 31 |
| `feature-hand-fast` | 1 | 1.5 → 0.0 | 5.88 / 26.5 → 0.30 / 1.3 | 0.08 / 0.4 → 0.08 / 0.3 | 0.25 / 0.81 → 0.24 / 0.68 | 99.1 → 99.1 | 101 | moved | 13 |
| `feature-hand-fast` | 2 | 38.7 → 0.0 | 11.61 / 51.2 → 0.07 / 0.3 | 0.08 / 0.4 → 0.04 / 0.2 | 0.33 / 7.78 → 0.24 / 0.67 | 98.3 → 99.1 | 163 | moved | 6 |
| `feature-hand-fast` | 3 | 24.7 → 0.0 | 177.37 / 519.2 → 0.32 / 1.4 | 0.05 / 0.2 → 0.04 / 0.2 | 0.27 / 1.55 → 0.23 / 0.66 | 98.3 → 98.3 | 101 | moved, 24 aside | 16 |
| `feature-hand-normal` | 1 | 1.9 → 0.0 | 3.81 / 16.8 → 0.54 / 2.2 | 0.06 / 0.3 → 0.06 / 0.3 | 0.26 / 0.77 → 0.25 / 0.69 | 99.2 → 99.2 | 102 | moved | 12 |
| `feature-hand-normal` | 2 | 0.7 → 0.0 | 3.93 / 17.7 → 0.38 / 1.5 | 0.38 / 1.6 → 0.05 / 0.2 | 0.27 / 0.81 → 0.25 / 0.69 | 99.2 → 99.2 | 101 | moved | 11 |
| `feature-hand-normal` | 3 | 1.5 → 0.0 | 1.39 / 6.3 → 0.44 / 1.9 | 0.26 / 1.2 → 0.04 / 0.2 | 0.26 / 0.76 → 0.25 / 0.69 | 99.2 → 99.2 | 102 | moved | 16 |
| `feature-hand-slow` | 1 | 0.6 → 0.0 | 2.01 / 7.8 → 0.44 / 1.8 | 0.02 / 0.1 → 0.02 / 0.1 | 0.25 / 0.72 → 0.24 / 0.67 | 98.3 → 98.3 | 101 | moved | 10 |
| `feature-hand-slow` | 3 | 0.6 → 0.0 | 1.81 / 7.2 → 0.39 / 1.5 | 0.02 / 0.1 → 0.02 / 0.1 | 0.25 / 0.72 → 0.24 / 0.67 | 98.3 → 98.3 | 101 | moved | 39 |
| `feature-held` | 1 | 36.1 → 0.0 | 17.10 / 82.5 → 0.10 / 0.5 | 0.06 / 0.3 → 0.02 / 0.1 | 0.39 / 11.34 → 0.22 / 0.64 | 57.5 → 72.9 | 136 | moved, 7 aside | 13 |
| `feature-held` | 2 | 28.4 → 4.2 | 19.86 / 95.9 → 1.39 / 6.8 | 0.33 / 1.6 → 0.02 / 0.1 | 0.37 / 10.29 → 0.22 / 0.69 | 59.1 → 68.4 | 118 | moved, 6 aside | 12 |
| `feature-held` | 3 | 45.6 → 0.0 | 6.99 / 40.1 → 0.20 / 1.1 | 0.35 / 1.9 → 0.07 / 0.4 | 0.39 / 6.58 → 0.23 / 0.66 | 95.6 → 100.0 | 184 | moved | 11 |
| `feature-held-fast` | 1 | 52.2 → 2.1 | 35.57 / 181.9 → 1.31 / 6.9 | 1.59 / 8.4 → 0.02 / 0.1 | 0.36 / 4.62 → 0.22 / 0.66 | 67.1 → 71.9 | 177 | moved, 7 aside | 10 |
| `feature-held-fast` | 3 | 4.3 → 0.0 | 1.64 / 9.4 → 0.17 / 0.7 | 0.60 / 2.7 → 0.07 / 0.3 | 0.29 / 0.94 → 0.23 / 0.66 | 100.0 → 100.0 | 104 | moved | 8 |
| `feature-knock` | 1 | 19.7 → 0.0 | 177.87 / 519.1 → 0.71 / 2.8 | 0.04 / 0.2 → 0.03 / 0.1 | 0.29 / 3.53 → 0.24 / 0.67 | 88.9 → 88.9 | 100 | as stored, 27 aside | 12 |
| `feature-knock` | 2 | 52.0 → 0.0 | 11.73 / 52.2 → 0.10 / 0.4 | 4.24 / 19.8 → 0.04 / 0.2 | 0.36 / 5.49 → 0.25 / 0.68 | 89.1 → 99.1 | 208 | moved | 11 |
| `feature-knock` | 3 | 47.3 → 0.0 | 123.98 / 458.4 → 0.80 / 3.1 | 0.20 / 0.8 → 0.07 / 0.3 | 0.31 / 25.89 → 0.24 / 0.67 | 89.1 → 89.1 | 100 | as stored, 101 aside | 20 |
| `feature-step` | 1 | 21.1 → 0.0 | 20.25 / 97.9 → 0.19 / 0.9 | 0.52 / 2.7 → 0.03 / 0.1 | 0.32 / 5.63 → 0.22 / 0.65 | 84.1 → 98.1 | 127 | moved | 10 |
| `feature-step` | 2 | 24.7 → 0.0 | 16.96 / 81.9 → 0.14 / 0.7 | 0.50 / 2.5 → 0.02 / 0.1 | 0.32 / 5.39 → 0.22 / 0.65 | 87.4 → 99.0 | 133 | moved | 6 |
| `feature-step` | 3 | 25.3 → 0.0 | 19.85 / 96.1 → 0.13 / 0.6 | 0.47 / 2.4 → 0.03 / 0.1 | 0.32 / 5.09 → 0.22 / 0.65 | 83.2 → 96.5 | 134 | moved | 15 |
| `feature-table-fast` | 1 | 30.7 → 0.0 | 22.07 / 107.3 → 0.11 / 0.5 | 0.21 / 1.0 → 0.02 / 0.1 | 0.29 / 5.96 → 0.20 / 0.62 | 58.2 → 69.2 | 144 | moved | 2 |
| `feature-table-fast` | 2 | 0.0 → 0.0 | 0.21 / 1.1 → 0.21 / 1.1 | 0.09 / 0.4 → 0.09 / 0.4 | 0.21 / 0.65 → 0.21 / 0.65 | 96.3 → 96.3 | 100 | unchanged (nothing to improve) | 2 |
| `feature-table-fast` | 3 | 0.0 → 0.0 | 0.99 / 4.7 → 0.13 / 0.6 | 0.11 / 0.5 → 0.05 / 0.2 | 0.22 / 0.67 → 0.21 / 0.64 | 100.0 → 100.0 | 100 | moved | 3 |
| `feature-table-normal` | 1 | 0.0 → 0.0 | 0.20 / 1.0 → 0.20 / 1.0 | 0.03 / 0.1 → 0.03 / 0.1 | 0.21 / 0.64 → 0.21 / 0.64 | 58.3 → 58.3 | 100 | unchanged (nothing to improve) | 2 |
| `feature-table-normal` | 2 | 0.4 → 0.0 | 1.45 / 7.6 → 0.27 / 1.0 | 0.19 / 0.8 → 0.07 / 0.3 | 0.24 / 0.69 → 0.23 / 0.66 | 100.0 → 100.0 | 100 | moved | 5 |
| `feature-table-normal` | 3 | 15.7 → 0.0 | 16.80 / 81.5 → 0.13 / 0.7 | 0.05 / 0.2 → 0.02 / 0.1 | 0.28 / 4.43 → 0.21 / 0.64 | 58.3 → 67.2 | 119 | moved | 11 |
| `feature-table-slow` | 1 | 3.6 → 0.0 | 4.20 / 20.4 → 0.17 / 0.8 | 0.05 / 0.2 → 0.03 / 0.2 | 0.24 / 0.82 → 0.23 / 0.66 | 98.8 → 99.7 | 104 | moved | 5 |
| `feature-table-slow` | 3 | 0.0 → 0.0 | 0.43 / 2.2 → 0.43 / 2.2 | 0.05 / 0.2 → 0.05 / 0.2 | 0.22 / 0.65 → 0.22 / 0.65 | 99.7 → 99.7 | 100 | unchanged (nothing to improve) | 10 |
| `feature-uneven` | 1 | 0.0 → 0.0 | 0.14 / 0.7 → 0.14 / 0.7 | 0.08 / 0.4 → 0.08 / 0.4 | 0.20 / 0.62 → 0.20 / 0.62 | 55.2 → 55.2 | 100 | unchanged (nothing to improve) | 2 |
| `feature-uneven` | 3 | 4.3 → 0.0 | 2.13 / 11.1 → 0.14 / 0.6 | 0.26 / 1.2 → 0.04 / 0.2 | 0.25 / 0.75 → 0.22 / 0.65 | 100.0 → 100.0 | 105 | moved | 12 |

### 3.2 Held out: noise seeds 4 to 6

Nothing was changed because of seeds 4 and 5. Seed 6 was made during the review. The rule that a carried group has to
fit was made for seed 1, where three passes kept frames 1.3-2.8° off, and was then measured on seed 6.

| Case | Seed | Wrong % | Worst pose, deg / mm | Median pose, deg / mm | Surface median / p95, mm | Coverage by right frames % | Right points after, % of before | Result | s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `color-hand-normal` | 4 | 0.0 → 0.0 | 0.53 / 2.4 → 0.53 / 2.4 | 0.11 / 0.5 → 0.11 / 0.5 | 0.25 / 0.69 → 0.25 / 0.69 | 99.2 → 99.2 | 100 | unchanged (nothing to improve) | 16 |
| `color-hand-normal` | 5 | 0.0 → 0.0 | 0.43 / 2.0 → 0.43 / 2.0 | 0.07 / 0.3 → 0.07 / 0.3 | 0.25 / 0.69 → 0.25 / 0.69 | 99.2 → 99.2 | 100 | unchanged (nothing to improve) | 22 |
| `color-hand-normal` | 6 | 0.0 → 0.0 | 0.42 / 1.9 → 0.42 / 1.9 | 0.04 / 0.2 → 0.04 / 0.2 | 0.25 / 0.68 → 0.25 / 0.68 | 99.2 → 99.2 | 100 | unchanged (nothing to improve) | 23 |
| `color-held` | 4 | 17.7 → 0.0 | 6.68 / 35.6 → 0.14 / 0.7 | 0.39 / 1.7 → 0.05 / 0.3 | 0.34 / 2.89 → 0.23 / 0.66 | 99.7 → 100.0 | 122 | moved | 18 |
| `color-held` | 5 | 28.9 → 0.0 | 24.43 / 117.9 → 0.20 / 0.9 | 0.11 / 0.6 → 0.02 / 0.1 | 0.33 / 6.62 → 0.22 / 0.65 | 57.3 → 69.3 | 141 | moved | 25 |
| `color-held` | 6 | 0.0 → 0.0 | 0.83 / 4.8 → 0.57 / 3.4 | 0.22 / 1.0 → 0.21 / 1.0 | 0.24 / 0.71 → 0.24 / 0.71 | 100.0 → 100.0 | 100 | moved | 25 |
| `color-step` | 4 | 19.9 → 0.0 | 2.10 / 11.0 → 0.14 / 0.6 | 0.61 / 3.1 → 0.05 / 0.2 | 0.32 / 1.09 → 0.21 / 0.64 | 98.8 → 99.7 | 125 | moved | 3 |
| `color-step` | 5 | 17.6 → 0.0 | 4.82 / 24.2 → 0.13 / 0.6 | 0.56 / 2.9 → 0.02 / 0.1 | 0.27 / 0.97 → 0.22 / 0.65 | 82.6 → 82.9 | 121 | moved | 4 |
| `color-step` | 6 | 26.0 → 0.0 | 2.09 / 10.6 → 0.14 / 0.6 | 0.78 / 3.7 → 0.05 / 0.2 | 0.35 / 1.37 → 0.22 / 0.64 | 98.2 → 99.7 | 135 | moved | 6 |
| `color-table-26` | 4 | 24.8 → 0.0 | 19.51 / 94.9 → 0.11 / 0.5 | 0.07 / 0.4 → 0.02 / 0.1 | 0.34 / 10.59 → 0.22 / 0.64 | 64.4 → 72.3 | 120 | moved, 5 aside | 8 |
| `color-table-26` | 5 | 57.2 → 2.3 | 15.16 / 73.8 → 1.38 / 6.7 | 1.67 / 8.3 → 0.04 / 0.2 | 0.31 / 5.32 → 0.22 / 0.70 | 54.8 → 71.9 | 228 | moved | 8 |
| `color-table-26` | 6 | 19.9 → 0.0 | 22.39 / 108.2 → 0.08 / 0.4 | 0.03 / 0.2 → 0.02 / 0.1 | 0.31 / 6.29 → 0.21 / 0.64 | 58.0 → 69.1 | 125 | moved | 9 |
| `color-table-fast` | 4 | 1.8 → 0.0 | 2.31 / 12.1 → 0.16 / 0.9 | 0.66 / 2.9 → 0.08 / 0.4 | 0.29 / 0.94 → 0.21 / 0.64 | 100.0 → 100.0 | 102 | moved | 4 |
| `color-table-fast` | 5 | 2.0 → 0.0 | 1.08 / 5.9 → 0.13 / 0.7 | 0.52 / 2.6 → 0.03 / 0.2 | 0.28 / 0.88 → 0.21 / 0.64 | 100.0 → 100.0 | 102 | moved | 15 |
| `color-table-fast` | 6 | 23.1 → 0.0 | 22.29 / 108.7 → 0.15 / 0.7 | 0.06 / 0.3 → 0.03 / 0.1 | 0.27 / 4.95 → 0.20 / 0.62 | 57.7 → 66.9 | 130 | moved | 4 |
| `color-table-normal` | 4 | 17.6 → 0.0 | 18.79 / 90.9 → 0.11 / 0.5 | 0.11 / 0.5 → 0.02 / 0.1 | 0.31 / 6.17 → 0.21 / 0.64 | 59.9 → 71.5 | 121 | moved | 6 |
| `color-table-normal` | 5 | 23.4 → 0.0 | 21.35 / 103.3 → 0.10 / 0.5 | 0.06 / 0.3 → 0.02 / 0.1 | 0.31 / 6.93 → 0.21 / 0.64 | 59.7 → 71.5 | 131 | moved | 4 |
| `color-table-normal` | 6 | 0.4 → 0.0 | 1.10 / 4.3 → 0.53 / 2.2 | 0.55 / 2.5 → 0.13 / 0.6 | 0.28 / 0.88 → 0.24 / 0.68 | 100.0 → 100.0 | 100 | moved | 14 |
| `color-uneven` | 4 | 38.5 → 0.0 | 16.48 / 80.1 → 0.12 / 0.6 | 0.14 / 0.8 → 0.03 / 0.1 | 0.30 / 4.84 → 0.21 / 0.63 | 59.9 → 70.1 | 163 | moved | 3 |
| `color-uneven` | 5 | 43.4 → 0.0 | 17.54 / 84.7 → 0.11 / 0.5 | 0.26 / 1.3 → 0.03 / 0.1 | 0.33 / 5.92 → 0.21 / 0.63 | 57.5 → 70.9 | 177 | moved | 2 |
| `color-uneven` | 6 | 1.0 → 0.0 | 1.29 / 6.0 → 0.14 / 0.6 | 0.69 / 3.3 → 0.05 / 0.3 | 0.29 / 0.93 → 0.23 / 0.65 | 100.0 → 100.0 | 101 | moved | 24 |
| `color-vase` | 4 | 0.0 → 0.0 | 0.21 / 1.0 → 0.21 / 1.0 | 0.13 / 0.5 → 0.13 / 0.5 | 0.28 / 0.78 → 0.28 / 0.78 | 52.9 → 52.9 | 100 | unchanged (shape does not hold the turn) | 1 |
| `color-vase` | 5 | 0.0 → 0.0 | 0.24 / 1.1 → 0.24 / 1.1 | 0.10 / 0.6 → 0.10 / 0.6 | 0.24 / 0.69 → 0.24 / 0.69 | 46.8 → 46.8 | 100 | unchanged (shape does not hold the turn) | 0 |
| `color-vase` | 6 | 1.9 → 1.9 | 48.16 / 233.7 → 48.16 / 233.7 | 0.31 / 1.3 → 0.31 / 1.3 | 0.47 / 1.21 → 0.47 / 1.21 | 73.8 → 73.8 | 100 | unchanged (shape does not hold the turn) | 7 |
| `feature-covered` | 4 | 58.5 → 0.0 | 179.96 / 519.3 → 0.12 / 0.6 | 177.08 / 519.1 → 0.02 / 0.1 | 0.31 / 6.64 → 0.24 / 0.67 | 83.0 → 92.8 | 141 | moved, 93 aside | 18 |
| `feature-covered` | 5 | 57.4 → 0.0 | 179.51 / 519.3 → 0.12 / 0.5 | 177.18 / 519.1 → 0.02 / 0.1 | 0.31 / 6.77 → 0.24 / 0.67 | 83.1 → 92.8 | 135 | moved, 94 aside | 25 |
| `feature-covered` | 6 | 58.5 → 0.0 | 179.97 / 519.3 → 0.13 / 0.5 | 177.07 / 519.1 → 0.03 / 0.2 | 0.32 / 6.49 → 0.24 / 0.67 | 83.0 → 92.8 | 139 | moved, 92 aside | 38 |
| `feature-hand-fast` | 4 | 3.0 → 0.0 | 5.32 / 24.1 → 0.08 / 0.4 | 0.43 / 1.9 → 0.04 / 0.2 | 0.27 / 0.91 → 0.24 / 0.67 | 99.1 → 99.1 | 103 | moved | 14 |
| `feature-hand-fast` | 5 | 1.5 → 0.0 | 5.16 / 23.3 → 0.39 / 1.8 | 0.74 / 3.3 → 0.14 / 0.6 | 0.28 / 0.98 → 0.24 / 0.69 | 99.1 → 99.1 | 102 | moved | 14 |
| `feature-hand-fast` | 6 | 57.8 → 0.0 | 6.37 / 30.4 → 0.12 / 0.6 | 1.17 / 5.4 → 0.04 / 0.2 | 0.37 / 3.50 → 0.24 / 0.67 | 86.7 → 99.1 | 237 | moved | 14 |
| `feature-hand-normal` | 4 | 0.8 → 0.0 | 1.16 / 4.8 → 0.43 / 1.9 | 0.22 / 0.9 → 0.06 / 0.3 | 0.26 / 0.75 → 0.25 / 0.69 | 99.2 → 99.2 | 101 | moved | 25 |
| `feature-hand-normal` | 5 | 0.0 → 0.0 | 0.99 / 4.4 → 0.37 / 1.7 | 0.44 / 2.0 → 0.07 / 0.3 | 0.27 / 0.77 → 0.25 / 0.69 | 99.2 → 99.2 | 100 | moved | 36 |
| `feature-hand-normal` | 6 | 0.4 → 0.0 | 3.46 / 15.7 → 0.47 / 2.1 | 0.07 / 0.3 → 0.07 / 0.3 | 0.26 / 0.73 → 0.25 / 0.69 | 99.2 → 99.2 | 100 | moved | 19 |
| `feature-hand-slow` | 4 | 0.0 → 0.0 | 0.40 / 1.6 → 0.40 / 1.6 | 0.03 / 0.1 → 0.03 / 0.1 | 0.24 / 0.67 → 0.24 / 0.67 | 98.3 → 98.3 | 100 | unchanged (nothing to improve) | 15 |
| `feature-hand-slow` | 5 | 0.6 → 0.0 | 1.96 / 7.7 → 0.28 / 1.1 | 0.03 / 0.1 → 0.03 / 0.1 | 0.25 / 0.71 → 0.24 / 0.67 | 98.3 → 98.3 | 101 | moved | 21 |
| `feature-hand-slow` | 6 | 0.0 → 0.0 | 0.97 / 4.1 → 0.43 / 1.9 | 0.03 / 0.1 → 0.03 / 0.1 | 0.24 / 0.69 → 0.24 / 0.67 | 98.3 → 98.3 | 100 | moved | 17 |
| `feature-held` | 4 | 17.7 → 0.0 | 6.09 / 33.2 → 0.20 / 0.9 | 0.70 / 3.4 → 0.05 / 0.3 | 0.43 / 3.19 → 0.23 / 0.66 | 99.8 → 100.0 | 122 | moved | 9 |
| `feature-held` | 5 | 28.8 → 0.0 | 24.33 / 117.4 → 0.17 / 0.9 | 0.18 / 0.9 → 0.02 / 0.1 | 0.33 / 6.66 → 0.22 / 0.65 | 57.3 → 69.3 | 141 | moved | 41 |
| `feature-held` | 6 | 0.0 → 0.0 | 0.81 / 4.8 → 0.46 / 2.1 | 0.28 / 1.1 → 0.22 / 1.1 | 0.25 / 0.75 → 0.24 / 0.71 | 100.0 → 100.0 | 100 | moved | 6 |
| `feature-held-fast` | 4 | 9.1 → 0.0 | 1.89 / 9.8 → 0.15 / 0.8 | 0.46 / 2.3 → 0.05 / 0.2 | 0.30 / 1.02 → 0.22 / 0.65 | 99.9 → 99.9 | 110 | moved | 5 |
| `feature-held-fast` | 5 | 6.4 → 0.0 | 2.77 / 14.1 → 0.17 / 1.0 | 0.69 / 3.4 → 0.08 / 0.3 | 0.31 / 1.09 → 0.23 / 0.66 | 100.0 → 100.0 | 107 | moved | 16 |
| `feature-held-fast` | 6 | 59.6 → 4.7 | 34.11 / 176.0 → 2.12 / 10.9 | 3.80 / 18.1 → 0.11 / 0.5 | 0.38 / 4.80 → 0.23 / 0.75 | 66.8 → 71.6 | 180 | moved, 13 aside | 24 |
| `feature-knock` | 4 | 32.4 → 0.0 | 178.92 / 519.3 → 0.33 / 1.4 | 0.09 / 0.4 → 0.07 / 0.3 | 0.28 / 4.46 → 0.24 / 0.67 | 88.6 → 88.6 | 101 | moved, 51 aside | 14 |
| `feature-knock` | 5 | 43.8 → 0.0 | 65.36 / 280.0 → 0.78 / 3.0 | 0.10 / 0.4 → 0.06 / 0.3 | 0.32 / 24.54 → 0.24 / 0.67 | 89.0 → 89.0 | 100 | as stored, 91 aside | 15 |
| `feature-knock` | 6 | 4.4 → 0.0 | 8.06 / 35.3 → 0.41 / 1.7 | 0.07 / 0.2 → 0.06 / 0.3 | 0.28 / 1.51 → 0.25 / 0.69 | 99.2 → 99.2 | 105 | moved | 21 |
| `feature-step` | 4 | 20.2 → 0.0 | 1.46 / 7.7 → 0.13 / 0.5 | 0.68 / 3.4 → 0.05 / 0.2 | 0.33 / 1.21 → 0.21 / 0.63 | 98.4 → 99.7 | 125 | moved | 6 |
| `feature-step` | 5 | 5.9 → 0.0 | 1.32 / 6.7 → 0.13 / 0.7 | 0.52 / 2.6 → 0.02 / 0.1 | 0.25 / 0.82 → 0.22 / 0.65 | 82.9 → 83.1 | 106 | moved | 4 |
| `feature-step` | 6 | 8.2 → 0.0 | 1.15 / 6.1 → 0.14 / 0.5 | 0.72 / 3.4 → 0.05 / 0.2 | 0.31 / 1.10 → 0.22 / 0.64 | 98.6 → 99.7 | 109 | moved | 3 |
| `feature-table-fast` | 4 | 1.8 → 0.0 | 2.31 / 12.1 → 0.16 / 0.9 | 0.67 / 2.9 → 0.07 / 0.4 | 0.29 / 0.95 → 0.21 / 0.64 | 100.0 → 100.0 | 102 | moved | 5 |
| `feature-table-fast` | 5 | 2.0 → 0.0 | 1.13 / 6.2 → 0.13 / 0.6 | 0.51 / 2.6 → 0.03 / 0.2 | 0.28 / 0.88 → 0.21 / 0.64 | 100.0 → 100.0 | 102 | moved | 4 |
| `feature-table-fast` | 6 | 23.1 → 0.0 | 22.30 / 108.7 → 0.15 / 0.7 | 0.04 / 0.2 → 0.03 / 0.1 | 0.27 / 4.96 → 0.20 / 0.62 | 57.7 → 66.9 | 130 | moved | 2 |
| `feature-table-normal` | 4 | 13.7 → 0.0 | 16.43 / 80.0 → 0.16 / 0.8 | 0.05 / 0.3 → 0.02 / 0.1 | 0.28 / 4.30 → 0.21 / 0.64 | 59.9 → 68.7 | 116 | moved | 10 |
| `feature-table-normal` | 5 | 23.2 → 0.0 | 19.17 / 92.4 → 0.14 / 0.7 | 0.95 / 4.8 → 0.02 / 0.1 | 0.35 / 6.71 → 0.22 / 0.65 | 58.7 → 70.5 | 130 | moved | 9 |
| `feature-table-normal` | 6 | 0.0 → 0.0 | 0.61 / 3.2 → 0.61 / 3.2 | 0.06 / 0.3 → 0.06 / 0.3 | 0.23 / 0.66 → 0.23 / 0.66 | 100.0 → 100.0 | 100 | unchanged (nothing to improve) | 6 |
| `feature-table-slow` | 4 | 6.7 → 0.0 | 12.30 / 60.9 → 0.27 / 1.4 | 0.02 / 0.1 → 0.02 / 0.1 | 0.25 / 1.50 → 0.23 / 0.65 | 96.6 → 99.1 | 107 | moved | 6 |
| `feature-table-slow` | 5 | 5.2 → 0.0 | 9.20 / 45.1 → 0.17 / 0.8 | 0.03 / 0.2 → 0.03 / 0.1 | 0.25 / 1.27 → 0.23 / 0.65 | 97.4 → 99.6 | 105 | moved | 9 |
| `feature-table-slow` | 6 | 4.8 → 0.0 | 6.96 / 33.8 → 0.42 / 2.1 | 0.04 / 0.2 → 0.04 / 0.2 | 0.25 / 1.12 → 0.23 / 0.66 | 98.2 → 99.7 | 105 | moved | 7 |
| `feature-uneven` | 4 | 35.8 → 0.0 | 14.21 / 69.2 → 0.10 / 0.5 | 0.35 / 1.8 → 0.03 / 0.1 | 0.30 / 3.97 → 0.21 / 0.63 | 57.6 → 69.1 | 156 | moved | 4 |
| `feature-uneven` | 5 | 41.5 → 0.0 | 17.57 / 85.1 → 0.09 / 0.5 | 0.52 / 2.6 → 0.02 / 0.1 | 0.31 / 5.52 → 0.21 / 0.63 | 57.7 → 69.9 | 171 | moved | 3 |
| `feature-uneven` | 6 | 2.6 → 0.0 | 2.09 / 10.5 → 0.81 / 3.9 | 0.13 / 0.7 → 0.12 / 0.5 | 0.24 / 0.69 → 0.23 / 0.67 | 100.0 → 100.0 | 103 | moved | 11 |

### 3.3 Without noise

| Case | Seed | Wrong % | Worst pose, deg / mm | Median pose, deg / mm | Surface median / p95, mm | Coverage by right frames % | Right points after, % of before | Result | s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `color-table-normal-clean` | 0 | 0.0 → 0.0 | 0.78 / 3.0 → 0.78 / 3.0 | 0.10 / 0.5 → 0.10 / 0.5 | 0.04 / 0.13 → 0.04 / 0.13 | 100.0 → 100.0 | 100 | unchanged (nothing to improve) | 10 |
| `color-vase-clean` | 0 | 82.3 → 82.3 | 9.70 / 49.4 → 9.70 / 49.4 | 4.48 / 20.0 → 4.48 / 20.0 | 1.58 / 4.52 → 1.58 / 4.52 | 55.1 → 55.1 | 100 | unchanged (shape does not hold the turn) | 11 |
| `feature-covered-clean` | 0 | 56.9 → 0.0 | 179.77 / 519.4 → 0.06 / 0.2 | 177.29 / 519.1 → 0.04 / 0.1 | 0.05 / 6.69 → 0.01 / 0.13 | 83.1 → 93.5 | 132 | moved, 100 aside | 19 |
| `feature-hand-normal-clean` | 0 | 0.0 → 0.0 | 0.14 / 0.6 → 0.14 / 0.6 | 0.05 / 0.2 → 0.05 / 0.2 | 0.01 / 0.09 → 0.01 / 0.09 | 98.8 → 98.8 | 100 | unchanged (nothing to improve) | 28 |
| `feature-held-clean` | 0 | 0.0 → 0.0 | 0.22 / 1.2 → 0.22 / 1.2 | 0.15 / 0.7 → 0.15 / 0.7 | 0.05 / 0.25 → 0.05 / 0.25 | 100.0 → 100.0 | 100 | unchanged (nothing to improve) | 4 |
| `feature-knock-clean` | 0 | 52.9 → 0.0 | 7.22 / 31.5 → 0.08 / 0.4 | 4.53 / 21.0 → 0.03 / 0.2 | 0.04 / 5.11 → 0.01 / 0.09 | 89.1 → 98.8 | 212 | moved | 21 |
| `feature-step-clean` | 0 | 21.1 → 0.0 | 1.39 / 7.5 → 0.05 / 0.2 | 0.73 / 3.6 → 0.02 / 0.1 | 0.13 / 1.15 → 0.04 / 0.12 | 97.5 → 99.8 | 127 | moved | 12 |
| `feature-table-fast-clean` | 0 | 0.0 → 0.0 | 0.21 / 1.1 → 0.21 / 1.1 | 0.13 / 0.7 → 0.13 / 0.7 | 0.05 / 0.23 → 0.05 / 0.23 | 100.0 → 100.0 | 100 | unchanged (nothing to improve) | 3 |
| `feature-table-normal-clean` | 0 | 0.0 → 0.0 | 0.39 / 1.6 → 0.39 / 1.6 | 0.08 / 0.3 → 0.08 / 0.3 | 0.06 / 0.17 → 0.06 / 0.17 | 100.0 → 100.0 | 100 | unchanged (nothing to improve) | 5 |

By the **first-frame** anchor `feature-step-clean` goes from 2.42° / 13.3 mm to 0.09° / 0.3 mm, `feature-knock-clean`
from 7.27° / 31.8 mm to 0.11° / 0.6 mm. The good passes without noise are left alone.

`feature-covered` (all seeds): the scanner was covered, and tracking came back 180° off. The frames after the cover
are more points, so they are the main part and the frames before it are set aside **whole**, about 100 frames, each
sound in itself. The best anchor had chosen the frames before the cover, so these are the "two sound groups" of the
brief: by that count none of the formerly right frames is kept, while the right points rise to 127-141 % and the
coverage by right frames from 83 to 92-94 %. By the first-frame anchor such a pass counts as all wrong, because its
first frame was set aside.

## 4. Other parts

100 noisy depth images once round (390°) each of three made-up parts, stored at the true poses; then only the poses
were changed. The expected answer was written down first (`examples/other_objects.rs`).

| Part | Fault put in | Expected | Wrong % | Worst pose, deg / mm | Surface p95, mm | Result |
| --- | --- | --- | --- | --- | --- | --- |
| bracket | none | unchanged, or as good as before | 0.0 → 0.0 | 0.00 / 0.0 → 0.00 / 0.0 | 0.64 → 0.64 | nothing to improve |
| bracket | one frame 3 deg off | that frame is put right or set aside | 0.8 → 0.0 | 3.00 / 12.3 → 0.04 / 0.4 | 0.75 → 0.64 | poses improved |
| bracket | 40 % turned by 180 deg | the group is set aside, or refused | 42.8 → 0.0 | 180.00 / 548.1 → 0.00 / 0.0 | 47.01 → 0.62 | poses as stored, 40 set aside |
| bracket | a fifth shifted by 3 mm / 1 deg | the group is put right or set aside | 17.9 → 0.0 | 1.00 / 7.6 → 0.10 / 0.5 | 2.46 → 0.65 | poses improved |
| bracket | drift of 0.02 deg per frame | drift taken out | 0.0 → 0.0 | 0.99 / 4.7 → 0.10 / 0.6 | 0.77 → 0.64 | poses improved |
| bracket | two groups without shared surface | both kept, one of them not checked | 0.0 → 0.0 | 0.00 / 0.0 → 0.00 / 0.0 | 0.61 → 0.61 | nothing to improve, 12 not checked |
| block | none | unchanged, or as good as before | 0.0 → 0.0 | 0.00 / 0.0 → 0.00 / 0.0 | 0.63 → 0.63 | nothing to improve |
| block | one frame 3 deg off | that frame is put right or set aside | 1.0 → 0.0 | 3.00 / 12.3 → 0.11 / 0.4 | 0.73 → 0.63 | poses improved |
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

On 6 virtual CPUs (Intel Xeon), nothing else running: two passes of 249 stored frames in 8 s each (goal: 60 s for
260), 600 frames in 28 s (115 s before the review). The times in the tables were taken with other work running and are up
to five times longer. Registering pairs uses all cores; for long passes the solve takes a growing part, and it uses all cores too since the
review.

## 6. The success measures

| # | Must hold everywhere | Result |
| --- | --- | --- |
| 1 | Benchmark numbers identical | Held: `track_compare.py` on full runs before the first change and on `46a9b03`: "All 39 cases have exactly the same quality numbers". Since then only `scancraft-refine` changed; the 20 Feature and Color cases with noise, run again on `bcf9d86`, have the same numbers except the times |
| 2 | Good passes stay good | Held: 27 good passes, 20 left alone, 7 improved. No worst error and no surface p95 rose, coverage at most 0.01 points lower, no right frame set aside |
| 3 | No higher wrong share, coverage by right frames not lower | Held on all 124 passes (largest loss 0.04 points). Sound group dropped although the best anchor chose it: `feature-covered` on all six seeds and `feature-covered-clean` |
| 4 | No right frame spoiled | Held: none on the benchmark, none on the other parts |
| 5 | Round parts never called checked | Held: `color-vase` on seeds 1 and 3-6, `color-vase-clean` and the cylinder are refused with "the part looks the same when it turns" |

| # | Target | Result |
| --- | --- | --- |
| 6 | Mean wrong share halved, at least 95 % of the right points kept | Met on every seed, see the table at the top. At least 100 % of the right points kept in every such pass; how `feature-covered` counts is in section 3.3 |
| 7 | `feature-covered` at most 5 % wrong on 4 of 5 seeds | Met: 0 % on all six |
| 8 | `feature-step-clean` at most 1.2° / 6 mm by the first-frame anchor, `feature-knock-clean` at most 5 % wrong | Met: 0.09° / 0.3 mm, 0 % |
| 9 | At most 60 s for 260 stored frames | Met: 8 s for 249 on 6 CPUs |

Two rules came from tuning seed 2 (`feature-covered`): the hold-out no longer treats two pieces as joined by links the
solution had given up, and it also accepts a gain that shows only in the worst links.

**Tests.** 23 in `crates/scancraft-refine/tests/checks.rs`, 8 unit tests, one short benchmark pass in
`crates/scancraft-pipeline/tests/pass_refine.rs`. Section 10 lists the rules that were switched off one at a time to see
a test fail.

## 7. What does not work, and what is not known

- **No real pass was checked.** One made-up scene and three made-up parts, with the simulator's noise. Real depth has
  errors that depend on the surface and the view, and real passes hold hands, cables and clutter. Run `refine_pass` on
  real passes before any button is built.
- **Round parts.** The check cannot help a Color pass round a smooth part, even when its colour or a fold in its
  surface shows the fault. It refuses the whole pass, also when single frames are far off: `color-vase` seed 2 keeps
  its frame 50° off, and the shifted fifth of the cylinder stays. Colour is not stored in a stored frame.
- **It refuses some passes it could have helped.** Shape has to stand out from the normals' noise, so short or
  half-size passes of a part with little shape are sometimes refused: 3 of 10 good short bracket passes with "the
  shape does not hold the scan", and 8 of 24 half-size block passes with drift with "no clear gain" (section 10).
- **Less than 0.8 mm is left alone**, also where the check could have gained a little.
- **Weakly held directions follow the stored poses.** Drift stays there. On the test bracket 0.4 mm along a wall was
  left, and up to 1.8 mm where a few frames see it nearly side-on.
- **"Not checked" frames can be wrong.** Nothing sees through them and too little holds them. When the main part
  moves, such a group keeps its place relative to the main frames it was stored against. The cases with lost frames
  keep up to three such frames 1.3-2.2° off (seed 2 `color-held`: 6.3 % of the points). Before the review most of them
  were set aside, by the same judgement that also set right groups aside.
- **Groups that share no surface** cannot be judged at all and are only listed. When the main part moves they follow
  the frame before them. If the main part had jumped and the tracker jumped back in the gap, that is wrong: in 16 of
  24 made-up passes of this kind (`half-way` in section 9) the right group was moved by 10° along with the repaired
  frames. Where the two share surface (the other 8) it stayed right.
- **Limits are partly fitted to this simulator:** 0.5 % seen through, 0.95 / 0.9 / 0.7 of the usual fit, the factor
  1.5 on the uncertainty, 1.6 and 1.75 times the noise of the normals, 0.8 mm. The usual fit itself is measured on each pass.
- **More than half wrong.** If most points come from frames that agree with each other in a wrong place, that group is
  taken as the main part. It is then sound in itself, only the smaller, right group is set aside.
- **A contradicting group is never moved back by a search** (step 4 of the brief). Groups come back only when direct
  links to the main part exist; one turned by 180° is set aside and could be placed with Align.
- `docs/README.md` does not list this report yet: it was outside the files of this job.

## 8. How the app should use it

- Offer it after Stop as "Check Pass", never run it silently. Input: the pass's stored frames plus `segment`, `frame`
  and `device_ms` from `tracking.csv`. It takes 8 s for 250 stored frames and about half a minute for 600 on 6 CPUs, takes a
  cancel flag, and uses all cores.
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
cargo run --release -p scancraft-refine --example hard_passes        # section 10; --only TEXT, --seed N
cargo run --release -p scancraft-refine --example refine_pass -- PASS_FOLDER --out CLOUD.ply
```

`refine_pass` reads `keyframes.bin`, `views.bin` and `tracking.csv` of a pass folder of a saved project
(`<project>/pass-<id>`), prints the decision, groups and reasons, and never writes into that folder.
A stored pass takes 20 to 400 MB; one seed takes about 3 GB.

## 10. Review

An independent review of `4e970b5` listed ten findings (three high, five medium, two low). Each was checked before
anything was changed.

| # | Finding | Checked | Now |
| --- | --- | --- | --- |
| 1 | Unlinked groups stay behind when the main part moves | Holds | They go along with the frames they were stored against, and links are searched again from there. If they share no surface, see section 7 |
| 2 | Right groups set aside because the check had moved the main part | Holds | Judged against the final main part, in every place they may have been stored against; not set aside if they would fit places of the main part that could not be proven |
| 3 | Crash on a short pass | Holds | A hold-out that hides every frame proves nothing; fewer than 10 predicted links prove nothing |
| 4 | A stored step across a jump counts in full | The rule was wrong; in the passes made for it the old code still repaired most jumps, with up to 7.9 mm left at the jump | The step is dropped if the surface contradicts it, and loses its weight if the other links do |
| 5 | A first frame 2-3° off is kept, "nothing to improve" | Holds | It is moved on its own proof. The pass hangs on the first frame that stands right |
| 6 | A plain plate or ball can count as held | Holds, and worse than reported: plates went from 0 to 92 % wrong and were accepted | Shape has to exceed the noise of the normals, for each pair and for all pairs of a frame together |
| 7 | Good short passes get slightly worse | Holds | A pass in which no frame would move by more than 0.8 mm on the surface is left bit for bit |
| 8 | Rules without a test | Holds | See the list below |
| 9 | 600 frames take 115 s, the report says "half a minute" | Holds | The solve uses all cores, the same bits for any number of threads: 28 s for 600 frames |
| 10 | Misleading reason with a still table in view | Holds | "Too few frames fit together to check the scan: they share too little shape, or something in view did not move with the part." |

**Hard passes.** `examples/hard_passes.rs` makes the passes of the review and more of the same kind. A *fault* is any
of: crash, more points wrong than before, a good pass worse by more than 0.05° or 0.5 mm, right frames lost or
spoiled, a free shape not refused. Noise seed 1:

| Passes | Number | With a fault before | With a fault now |
| --- | --- | --- | --- |
| One side drifts by 1.5-3°, a gap, 14 frames that fit its end | 72 | 58 | 0 |
| The same with only the first frame 3° off | 24 | 18 | 0 |
| A few frames from each of 2 to 5 sides | 14 | 1 of the 6 that were run | 1 |
| Plates, balls and cylinders, 200-400 mm away | 22 | 16 | 0 |
| Good short passes | 20 | 16 | 0 |
| Closed round with a jump of 20°, or the first or last frame 2-3° off | 18 | 0 | 0 |
| Open and sparse rounds with a jump, a slip or one wrong frame; coming back after a gap | 52 | not run | 0 |
| The first side jumps by 10° half-way, the other was stored against its first half | 24 | not run | 16 |

- The one fault among the "sides" is a pass where one frame per side is 1° off. The one in the main side is put right,
  the one in the side nothing links stays, and the common tie of the score moves: worst pose 0.88 → 0.94°.
- The last row is the limit in section 7, not a repaired fault. The row was added after a test showed that a right
  group was set aside when it had been stored against the frames before a jump.
- Seed 2 gives the same: that one fault, and 15 of 24 in the last row.
- **The benchmark** has no violation of a "must" on any seed. More good passes are left alone (20 of 27, before 6),
  and a little more wrong surface stays in the passes with lost frames (section 7).

**Rules switched off by hand**, one at a time; a test fails for each: too few linked frames, shape does not hold the
scan, more than half to go, small gain, long hold-out blocks, fewest predicted links, weak hold of the stored poses,
proof of single frames, a stored step losing its weight, a stored step dropped at a jump, 0.8 mm, noise of the normals
per pair and per frame, a group excused for an unproven move, how well a carried group has to fit, the first right
frame as the tie. On the code before the review 9 of the 23 tests in `checks.rs` fail; finding 4 is covered by a unit
test of the solver and by the test of one wrong frame.