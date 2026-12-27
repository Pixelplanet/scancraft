# Hybrid HD exposure timing and finished surfaces, 2026-12-27

**Keep the current replay and live rules.** The four stripes span about 20 ms. Motion within them makes a measurable ripple in individual depth pictures. Removing the predicted component made little difference to the finished handheld clouds and broke a turntable trajectory. The RGB exposure is much closer to the stripes than the dots are. Moving the RGB projection back a few milliseconds made both handheld Color clouds slightly rougher.

Base `a40172b4`, offline only. These are private recordings. H-C and H-F identify the two handheld Color and Feature passes each. The other seven are slow turntable controls. A local replay build enabled `hybrid_movement` for every comparison, including the baseline, and otherwise kept the recorded settings. In particular these are the older fusion settings. Do not compare the absolute scatter below to the isolated part or one-layer fusion in [the quality report](2026-12-26-hybrid-quality.md).

## 1. RGB relative to the stripes

Negative means RGB earlier. I forced Feature tracking in a separate timing replay, including for Color recordings. I sampled two consecutive inputs every 20 handheld or 40 turntable inputs, requiring tracked neighbours and intervals no longer than 170 ms. The RGB trailer was typically 2–3 ms **later** than the depth counter. That does not date the optical exposures within a Hybrid packet.

1. Project depth into the calibrated, distorted colour image. Use corners near projected depth and bidirectional pyramidal Lucas–Kanade flow with a 1.2 px round-trip check. Subtract the displacement predicted from shape poses. To get pixels per millisecond of delay, perturb **both** ends by 10 ms using central differences of the rigid motion at the points, taking the source pixel back before moving it forward. Regress median residual per pair on median sensitivity, with a robust 0.7 px transition. Intervals below are the 10th and 90th percentiles over 300 pair bootstraps. They do not include calibration or tracking bias.
2. Independently of the corner tracks, compare gradient directions in the four-stripe mean image with the RGB gradients at projected surface points. Search a 2 px displacement grid, interpolate the score cubically and fit one constant image shift plus a delay times the median projected velocity. The two numbers in parentheses are fits on alternating sampled pairs. This check shares depth and pose estimates. Its median velocity approximation is weaker for rotation and non-uniform flow.

| Pass | Pairs | Flow delay, ms [10%, 90%] | Edge delay, ms (split fits) |
| --- | ---: | ---: | ---: |
| H-C1 | 61 | −4.77 [−5.89, −3.42] | −0.75 (−0.67, −0.87) |
| H-C2 | 97 | −4.17 [−4.85, −3.57] | −0.26 (−0.65, +0.44) |
| H-F1 | 69 | −1.29 [−1.86, −0.65] | −2.47 (−2.99, −2.06) |
| H-F2 | 52 | −1.15 [−1.98, −0.08] | −1.75 (−1.53, −1.64) |
| F75 | 30 | −10.9 [−41.2, +28.8] | +22.5 (−40, +40) |
| F3 | 25 | +73.3 [−49.9, +81.0] | +40 (+40, +40) |
| XF | 33 | −21.0 [−128.0, +64.9] | −2.0 (+15.6, −8.8) |
| C2 | 30 | −15.5 [−30.5, +17.5] | +13.9 (+13.8, +15.4) |
| C3 | 21 | −23.7 [−70.6, −1.9] | +9.4 (+8.3, +12.7) |
| C60 | 16 | −44.3 [−136.5, −9.3] | +2.1 (−13.7, +10.7) |
| XC | 27 | +6.6 [−9.8, +23.0] | −0.7 (−2.4, +2.2) |

Pooled handheld flow gives −2.76 ms [−3.15, −2.25]. The methods disagree by up to 4 ms on individual passes. Treat this as a few milliseconds of uncertainty, not a calibrated exposure trigger. The turntable delay is **unresolved**. Median flow sensitivity there is only 0.0055–0.014 px/ms versus 0.118–0.152 handheld. Constant motion largely cancels when shifting both ends. Some edge fits hit the ±40 ms search boundary. Neither handheld method supports moving RGB by the [30 ms dots-to-stripes interval](2026-12-27-hybrid-time-gap.md).

## 2. Timing inside the four steps

I projected each raw stripe onto a horizontal carrier of two cycles in a 26 by 8 px Hann-windowed patch, removing DC and undoing the nominal quarter-turn steps. The negative spatial frequency convention was consistent across the four passes. For each patch, the change in mean carrier phase between pictures divided by elapsed time estimates angular speed. Regress each step's angle relative to the mean on that speed, averaging its residual over the pair. Keep amplitude above 10, advance below 2.35 rad and step residuals below 0.6 rad. A second estimate using the native four-step phase as the reference can resolve opposite-step separations but biases the even and odd centres together. I used the independent spatial carrier for the four times.

| Handheld | Picture pairs | Patches, both eyes | Step 0, ms | Step 1 | Step 2 | Step 3 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| H-C1 | 61 | 8,695 | −9.59 | −2.74 | +3.61 | +10.03 |
| H-C2 | 95 | 8,279 | −9.57 | −2.75 | +3.47 | +10.01 |
| H-F1 | 64 | 4,849 | −9.98 | −2.84 | +3.78 | +10.26 |
| H-F2 | 52 | 2,911 | −9.72 | −3.40 | +3.31 | +10.50 |
| Pooled | 272 | 24,734 | −9.67 | −2.83 | +3.57 | +10.12 |
| 5–95% pair bootstrap | | | −9.82…−9.53 | −2.95…−2.70 | +3.43…+3.70 | +9.91…+10.26 |

The reference is the centre of the four exposures. The largest left/right difference in a pooled step estimate is 0.12 ms. These are effective optical times under a local constant-velocity approximation. Absolute trigger times were not measured.

The cosine component uses steps 0 and 2, the sine component 1 and 3. Their centres differ by about 6.7 ms. To first order this puts half that separation times angular speed into a cosine at twice the stripe phase. In depth, regressing the fitted sine and cosine coefficients against the median fixed-pixel depth change per millisecond gave −0.04 and **+2.97 ms** on 11,314 paired patches (over 120 shared pixels, RMS below 0.55 mm, absolute depth rate below 0.1 mm/ms). Rate limits of 0.05 and 0.2 gave +2.94 ms each. This independently checks the sign and scale.

For each dense 16 by 16 patch with at least 170 depths and under 14 mm range, fit a quadratic in image coordinates, then add sine and cosine of twice the left phase. Speed is the median relative speed of visible points from the nearby shape poses. The ripple column is the RMS of the fitted harmonic, including its noise floor. The last column is an optimistic per-patch fit using the observed depth itself, not the correction tested in replay.

| Speed bin, mm/s | Median speed | Frames / patches | Ripple median [quartiles], mm | Median depth RMS without / with harmonic fit, mm |
| --- | ---: | ---: | ---: | ---: |
| Slow, 0–25 | 19.9 | 28 / 1,159 | 0.041 [0.026, 0.061] | 0.265 / 0.260 |
| Near 50, 25–75 | 50.3 | 157 / 8,793 | 0.068 [0.040, 0.104] | 0.277 / 0.263 |
| Near 100, 75–150 | 96.2 | 69 / 3,654 | 0.093 [0.054, 0.151] | 0.310 / 0.284 |
| Near 200, 150–250 | 167.2 | 11 / 357 | 0.167 [0.092, 0.266] | 0.362 / 0.277 |

The last bin has only 11 frames and is weighted toward its slow end. It is not a precise reading at 200 mm/s.

## 3. Which matters to the finished cloud?

Two separate offline interventions, each compared with the same baseline. Neither is in the product.

- **RGB** used the flow estimates rounded to 4.5 ms earlier for Color and 1.25 ms earlier for Feature. Interpolate from the baseline's previous tracked pose to the current one (shortest rotation, linear translation, adjacent tracked inputs less than 160 ms apart). Compose the resulting change of sensor coordinates into the frame's RGB extrinsic before processing it. This tests the effect of using a shifted projection without asking a live estimator to predict its own answer. It uses precomputed poses and does not establish a live implementation or painting quality.
- **Stripe** added `(3.5 / 30) * shift_px * cos(2 * phase_left)` to the matched disparity before the median check. This is the first-order stereo equivalent of moving both quadratures to their midpoint. The shift is the interpolated local fringe-minus-dot disparity from `movement.rs`. I tried finite shifts above 0.6 px in magnitude to avoid small noisy corrections. This does not guarantee bit identity on a static scene. The median whole-picture shift magnitude on C60 was only 0.034 px, yet some local changes were enough to alter tracking.

Cloud roughness is the median local RMS in millimetres. Sample 10,000 points uniformly without replacement from each exported cloud (seed 42). Use neighbours within 2 mm, at least 16, with second moment along the second principal direction above 0.12 mm². Fit a quadratic in the local principal frame. The statistic covers the whole cloud including surroundings. It mixes noise, edges and alignment scatter. Different runs sample different points. Small differences should not be read as sub-micron accuracy.

| Mean of handheld pass medians, mm | Baseline | RGB | Stripe |
| --- | ---: | ---: | ---: |
| Color | 0.5252 | 0.5296 | 0.5210 |
| Feature | 0.5638 | 0.5638 | 0.5615 |
| All four | 0.5445 | 0.5467 | 0.5413 |
| Lost inputs of 5,827 | 164 | 185 | 166 |

Stripe timing matters more to single-picture depth. Its tested correction reduced finished scatter by only 0.0032 mm on average. RGB timing did not improve it. Neither trial justifies the trajectory risk.

### Every pass

Triples are **baseline / RGB / stripe**. Lost counts are the replay's lost state, separate from inputs without geometry. Time is median logged processing milliseconds per input. The laptop was shared and load varied considerably. The offline RGB table was prepared outside the timed interval, and the stripe trial logged shift diagnostics. These times cannot resolve a 3 ms incremental cost.

| Pass | Inputs | Lost | Cloud RMS, mm | Time, ms |
| --- | ---: | --- | --- | --- |
| H-C1 | 1267 | 9 / 9 / 13 | .5053 / .5083 / .5087 | 55.6 / 126.9 / 62.2 |
| H-C2 | 2012 | 36 / 57 / 35 | .5451 / .5510 / .5334 | 55.2 / 98.7 / 65.4 |
| H-F1 | 1475 | 86 / 86 / 87 | .5242 / .5242 / .5232 | 55.1 / 70.3 / 89.1 |
| H-F2 | 1073 | 33 / 33 / 31 | .6034 / .6034 / .5997 | 50.2 / 108.0 / 77.2 |
| F75 | 1211 | 0 / 0 / 0 | .7852 / .7852 / .7853 | 66.3 / 51.0 / 54.3 |
| F3 | 1037 | 0 / 0 / 0 | .7486 / .7486 / .7549 | 51.4 / 45.4 / 44.5 |
| XF | 1353 | 0 / 0 / 0 | .7909 / .7909 / .7896 | 48.4 / 43.1 / 42.8 |
| C2 | 1211 | 0 / 0 / 0 | .7645 / .7695 / .7658 | 66.2 / 160.0 / 49.8 |
| C3 | 859 | 0 / 0 / 0 | .7424 / .7533 / .7476 | 68.5 / 53.7 / 51.3 |
| C60 | 892 | 34 / 25 / 183 | .7757 / .7752 / .8077 | 54.6 / 51.3 / 48.2 |
| XC | 1087 | 0 / 0 / 0 | .7884 / .7848 / .7887 | 80.4 / 53.2 / 58.4 |

### Pose checks

Every input matched the baseline device timestamp in order. Changed counts include any difference in the translation or rotation read from the log, including held poses while lost. Large differences count only inputs tracked or slow in both runs, over 3° or 10 mm from baseline. This is a divergence check, not a count of proven wrong poses. The last column independently checks orientation RMS in degrees against a fitted steady turn, without using that fit to place frames.

| Pass | Changed RGB / stripe | Large RGB / stripe | Max rotation difference RGB / stripe, ° | Max translation difference RGB / stripe, mm | Steady-turn RMS baseline / RGB / stripe, ° |
| --- | --- | --- | --- | --- | --- |
| H-C1 | 1265 / 1266 | 1 / 6 | 2.93 / 2.36 | 14.3 / 37.5 | — |
| H-C2 | 2011 / 2011 | 153 / 1 | 15.64 / 3.36 | 56.8 / 7.5 | — |
| H-F1 | 0 / 1472 | 0 / 3 | 0 / 3.12 | 0 / 23.8 | — |
| H-F2 | 0 / 1072 | 0 / 6 | 0 / 2.74 | 0 / 18.6 | — |
| F75 | 0 / 1095 | 0 / 0 | 0 / .93 | 0 / 2.8 | .57 / .57 / .53 |
| F3 | 0 / 1033 | 0 / 657 | 0 / 11.04 | 0 / 55.6 | 3.37 / 3.37 / 5.11 |
| XF | 0 / 1348 | 0 / 0 | 0 / .55 | 0 / 1.9 | .48 / .48 / .51 |
| C2 | 1210 / 774 | 615 / 298 | 14.45 / 4.78 | 81.2 / 27.1 | 5.60 / 7.32 / 5.01 |
| C3 | 858 / 803 | 769 / 408 | 15.88 / 5.91 | 76.2 / 36.1 | 2.34 / 6.70 / 3.04 |
| C60 | 891 / 817 | 681 / 462 | 26.67 / 180.00 | 81.8 / 627.1 | 1.73 / 8.16 / 19.02 |
| XC | 1086 / 729 | 460 / 79 | 9.50 / 8.17 | 39.9 / 24.0 | 2.29 / 2.15 / 2.41 |

C60 illustrates why lost counts alone are unsafe. RGB lost nine fewer pictures but orientation RMS against the steady turn rose from 1.73° to 8.16°. With stripe correction 207 inputs changed tracked availability (178 dropped, 29 regained). The resulting trajectory covered only 28° of fitted turn versus 245° in the baseline. Even F3, with no losses in any run, diverged by up to 11°.

## Decision and checks

Both experiments were removed. The branch adds no runtime code, capture setting, projection change or live cost. Old recordings, stationary scans and new passes keep the original behaviour. No new rule remains to test. No scanner was used.

- Eleven shape-only timing replays and eleven baseline / eleven RGB / eleven stripe replays. No input project was modified.
- After restoring the source, `cargo test --release -p scancraft-hybrid -p scancraft-color -- --skip discovery` passed 12 Hybrid and 19 colour tests. One ignored simulator timing measurement stayed ignored.
