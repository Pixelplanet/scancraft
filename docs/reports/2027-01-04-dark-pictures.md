# Dark pictures on a turntable

## Good enough (copy into the report and commit before the first number)

1. The ten good passes and `turn1`, `turn2`: no tracked frame fewer, median and 95 % error against the stickers never more than 5 % worse than `agent/next-0103`.
2. `dec15a3` and `dec15a4`: either the turn is followed (median error against the stickers below 3 mm), or at most 5 seconds of wrongly placed frames stay in the pass and the user is told why.
3. The simulator tests of Color, Feature, the notice and the still rule stay green without changed limits.
4. At most 3 ms more per picture at the median.
Do not move a limit until a pass gets through. If one is not met, say which.

## 1. What the detector sees

The baseline is 6605a003. These are offline release replays of the original picture pairings with the capture's depth rules. Color uses anchor, edge rejection, joint fit, shape fallback until colour leads and return confirmation. Feature uses the recorded settings. Tracking counts include Slow. The five unlit recordings are labelled A1–A4 and B1 in the order of the brief. The remaining labels denote the same controls as the notice review.

On A3, every one of 624 frames reported tracking. No colour pose was proposed. The tracker refused 512 weak keyframes despite a median of 1,021 corners per detected picture. The ordinary detector starts at FAST 12. Its existing lower threshold on a cropped weak track requires an existing colour map. It cannot help bootstrap a track on an uncropped background. A4 had 18 priors, so treating every proposal as reliable would also miss a failure.

Variant A samples the central half of the half-resolution image in each dimension every seventh pixel. At median luma below 32 it smooths once before FAST. The threshold is the maximum of 3, one twelfth of the 10th–90th percentile luma span and half the upper quartile of adjacent differences rounded up, capped at the original threshold. The noise estimate includes edges. The number of corners, depth rules, matcher and pose requirements retain their original limits. Only Hybrid HD Color turntable tracking opts in. A mapped capture volume uses the previous detector.

The baseline minimum sampled median luma on the seven Color controls was 55. None of those pictures can enter the dim path. The other five controls used Feature. I ran A separately on the five unlit passes. The full control replay below tests the combined change.

For each tenth picture of A, a second detector pass used the original settings on the same depth and tracker state. Counts below are medians over these paired probes. The next column counts samples with at least 20 depth-backed features, necessary but insufficient for a colour keyframe. Times are medians in ms for half-resolution preparation plus detection and description over the full replay, excluding the extra probes. The controls and timing runs used eight logical processors at below-normal priority.

| Pass | Tracked baseline → A / frames | Corners old → A | With depth old → A | ≥20 old → A / samples | Detector old → A |
|---|---:|---:|---:|---:|---:|
| A1 | 194 → 194 / 914 | 1022 → 1001.5 | 11.5 → 11.5 | 30 → 29 / 92 | 4.96 → 5.02 |
| A2 | 161 → 161 / 413 | 1038 → 665 | 13 → 10 | 19 → 19 / 41 | 4.84 → 4.73 |
| A3 | 624 → 392 / 624 | 1018 → 1200 | 12 → 17 | 13 → 25 / 63 | 5.16 → 6.40 |
| A4 | 406 → 275 / 451 | 1037 → 925 | 38 → 40 | 44 → 44 / 45 | 5.21 → 5.48 |
| B1 | 194 → 194 / 673 | 992 → 992 | 17 → 17 | 30 → 30 / 67 | 5.02 → 5.15 |

A3 is short of usable depth. A4 usually has enough depth to start, yet even A proposed only eight colour poses. Lowering a threshold does not make the detected points reliable correspondences on the moving part. The tracker cannot safely recover these turns by detection alone. A2 also lost some depth-backed features. B1's centre was bright, all 67 sampled feature lists matched exactly.

### Independent rotation check

An initial fit from generic optical flow was unreliable, including no usable fit on A3. I discarded that estimate. Instead I followed moving elliptical stickers in every eighth colour exposure, undistorted their centres, fitted a shared rotation axis and rate offline and then fitted the angle separately at each sample from the visible tracks. These measurements never enter the tracker. They give a faster turn than the preliminary estimate of about 2°/s.

| Pass | Sticker tracks | Reprojection RMS px | Seconds | Middle / final angle ° | Fit °/s |
|---|---:|---:|---:|---:|---:|
| A1 | 21 | 0.50 | 49.40 | 104.08 / 206.89 | 4.19 |
| A2 | 14 | 0.31 | 22.25 | 47.85 / 93.76 | 4.22 |
| A3 | 22 | 0.56 | 32.43 | 67.35 / 134.56 | 4.14 |
| A4 | 20 | 0.51 | 24.89 | 51.85 / 103.66 | 4.16 |
| B1 | 13 | 0.31 | 38.85 | 82.83 / 164.38 | 4.23 |

## 2. When picture motion contradicts the pose

A weak colour frame alone does nothing. On a Hybrid Color turntable pass with no platter or object volume, a tracker that has demonstrated it can hold the shape, a fixed colour hint or a reliable depth-backed colour anchor prevents this extra check. A colour prior with little current depth may still be following the background. Normal tracking and the existing notice continue.

Variant B samples about once per second. It compares 11×11 patches across the central half of the quarter-resolution image. At least 12 textured patches spanning one sixth of both image dimensions have to agree, at least half the moving votes, each with a substantially smaller squared difference than at zero displacement. A shift needs at least two pixels. Three successive intervals with no reversal are required. A gap over 1.6 s breaks the chain. The pose must stay within 1.25° and within 3 mm at a point 300 mm ahead throughout the run. This last point only measures pose change. No axis, speed or picture shift supplies any pose.

On contradiction the worker takes back the interval's keyframes and pictures and enters the existing lost and trial-recovery path. The warning says that too little print is visible and suggests adding light. A moving background that fills much of the picture could still imitate this signature. A blank object against a blank background gives no motion evidence. I cannot guarantee that all scenes are distinguishable.

B left the first depth-only frame on A3, A4 and B1 because the first picture arrived later. C includes that short stationary lead-in in the rollback. Once pictures have started, a missing picture breaks the run. Earlier supported placements stay outside the rollback.

This exposed a separate failure in C. The A4 recovery trial accumulated 20° of pose rotation even though its pictures had not confirmed the turn. The existing release for an out-of-range part admitted that trial, leaving 210,172 points. D requires the existing depth-backed picture agreement used for a scan falling behind the turn. A trial can still run, but its poses alone cannot unlock this hold. This changes only the new print warning.

D also exposed a regression on A1. Small initial pose jumps had cleared the list of suspect keyframes. The new notice spoke sooner than the old one and left a cloud the old one removed. E resets the consecutive motion votes on such a jump but keeps unsupported startup keys pending. Once the pose has turned 20°, the earlier turn stays protected on reset. An interruption or a return of supported tracking still breaks the chain. E is the proposed version. No acceptance or simulator limit changed.

### Unlit results

Each cell gives tracked frames / final fused points after dropping unproved trials. Earlier Tracking rows in the replay log stay visible even when the pass later takes back the corresponding geometry. The point count comes from the final replay summary, since the last frame's running total can still include a trial. All five passes ran on all five variants.

| Pass | Baseline | A detector | B hold | C lead-in | D recovery | E rollback |
|---|---:|---:|---:|---:|---:|---:|
| A1 | 194 / 0 | 194 / 0 | 120 / 25,543 | 120 / 25,543 | 120 / 25,543 | 120 / 0 |
| A2 | 161 / 83,002 | 161 / 79,514 | 161 / 79,514 | 161 / 79,514 | 161 / 79,514 | 161 / 79,514 |
| A3 | 624 / 22,743 | 392 / 19,304 | 66 / 7,684 | 66 / 0 | 66 / 0 | 66 / 0 |
| A4 | 406 / 22,915 | 275 / 15,224 | 63 / 9,991 | 76 / 210,172 | 63 / 0 | 63 / 0 |
| B1 | 194 / 23,270 | 194 / 23,270 | 56 / 17,080 | 56 / 0 | 56 / 0 | 56 / 0 |

**The two jars pass by refusing the unsupported placement.** E first warned at 4.148 s on A3 and 4.525 s on A4, measured from the first processed frame. They stayed lost after that. No wrongly placed geometry remained. B1 warned at 4.574 s. A1 warned at 7.213 s and retained nothing. A2 still slips. At its last tracked frame the absolute rotation from the original pose was 29.78° (baseline 27.97°), against 46.06° of sticker motion from the first exposure. This comparison is approximate because depth starts before the first exposure and rotation magnitude alone does not check the axis. A2 is moving and has some colour support, so this stationary-pose test does not catch it.
