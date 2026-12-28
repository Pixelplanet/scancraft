# Hybrid HD turntable stability, 28 December 2026

> **Update, same day (last section):** measured against the marker stickers on the turntable, weight 8 is
> better than weight 3. Capture version 2 now stands for weight 8. It is still off for new passes.

**Keep the current defaults. Test joint Color at weight 3 next.** With this setting the worst orientation spread
across five passes was 0.94° (8 gave 1.91°, 32 gave 3.10°). All 60 joint runs lost zero pictures.
There is a tradeoff even at 3. XCs went from 0.79° to 0.94° maximum spread, and repeatability cannot
exclude a systematic error. F3 still needs better shape constraints. No threshold or motion prior was added.

## Where the paths split

130 offline replays starting from `35fb1d06`. Each plain row uses four runs, original depth then seeds
11, 29 and 53. Hybrid movement was enabled locally throughout. Immediately after placed depth conversion,
perturb valid pixels only, before cropping. Use a uniform ±0.05 mm field bilinearly interpolated from a
4-pixel lattice, rounded to the depth unit. For each zero-based image j, start a wrapping u64 at
`(seed * 1234567891234567) XOR j`. For each lattice point in raster order update
`r = r * 6364136223846793005 + 1` and use `((r >> 40) / 8388608.0 - 1) * 0.05` mm.
No changes to dots, colour pairing, timestamps or recordings. Instrumentation stayed outside the patch.

Common means tracking or slow in all four. Rotation and translation are median / p95 / max over
common inputs of the largest of six pairwise pose differences, in the shared initial frame. Lost and
steady RMS list all four runs in order. Fit a separate constant angular velocity and centre to each
trajectory using device time, robust soft-L1 on translation in mm and rotation vector times 300.
Report RMS orientation residual. This is a retrospective check only. No pose uses a rate or axis.
The ms column pools processing times over all four runs and gives the median. See timing controls below.

Step splits compare **increments** from the previous processed picture in that picture's frame.
Entries give zero-based processed index, maximum angular disagreement and number of pairs above
0.5° out of six possible. Only pairs tracking at both ends contribute. Peaks are more than 50 inputs
apart. Three pairs can reflect one outlier. Six means all runs disagree pairwise. The h rows are handheld.

| Pass | Fit | Common/inputs | Lost | Rotation ° | Translation mm | Largest step splits (°, pairs) | ms | Steady RMS ° |
|---|---|---|---|---|---|---|---|---|
| C60 | plain | 663/892 | 34/195/55/0 | 90.88/179.62/179.99 | 455.37/621.88/624.43 | 728 (9.98, 6), 781 (8.84, 5), 457 (6.1, 3) | 53.7 | 1.73/18.96/2.27/1.24 |
| F3 | plain | 1037/1037 | 0/0/0/0 | 6.98/26.36/29.47 | 35.76/143.41/156.91 | 895 (2.31, 6), 647 (1.99, 3), 436 (1.96, 5) | 68.9 | 3.37/2.9/9.35/4.67 |
| C3 | plain | 859/859 | 0/0/0/0 | 4.82/19.42/20.68 | 27.72/115.4/123.85 | 673 (4.01, 5), 488 (3.51, 3), 724 (2.81, 3) | 61.2 | 2.34/3.14/8.63/2.44 |
| F75 | plain | 1211/1211 | 0/0/0/0 | 0.46/0.85/1.89 | 1.98/3.04/5.84 | 1155 (0.65, 1), 146 (0.44, 0), 523 (0.39, 0) | 50.1 | 0.57/0.63/0.52/0.49 |
| C2 | plain | 1211/1211 | 0/0/0/0 | 7.84/9.86/10.71 | 43.0/55.93/60.88 | 961 (3.28, 3), 223 (2.1, 3), 889 (1.85, 3) | 50.3 | 5.6/5.84/6.68/6.67 |
| XF | plain | 1353/1353 | 0/0/0/0 | 0.11/0.21/0.56 | 0.58/0.98/2.7 | 1263 (0.56, 3), 1323 (0.4, 0), 1082 (0.37, 0) | 42.9 | 0.48/0.47/0.47/0.48 |
| XC | plain | 1087/1087 | 0/0/0/0 | 0.88/6.93/8.58 | 3.53/37.2/46.91 | 1034 (3.55, 3), 914 (2.55, 4), 509 (2.33, 6) | 45.8 | 2.29/2.03/2.34/2.26 |
| F2 | plain | 1320/1320 | 0/0/0/0 | 1.06/2.58/3.54 | 5.89/14.93/20.07 | 1066 (1.35, 3), 175 (1.32, 4), 804 (1.14, 4) | 37.8 | 2.11/2.11/1.88/1.98 |
| XFs | plain | 1675/1675 | 0/0/0/0 | 0.31/0.46/0.65 | 1.56/2.57/3.4 | 985 (0.36, 0), 1500 (0.3, 0), 1594 (0.29, 0) | 37.2 | 0.57/0.65/0.55/0.66 |
| XCs | plain | 1298/1298 | 0/0/0/0 | 0.27/0.54/0.79 | 1.1/2.01/3.47 | 1140 (0.67, 1), 1275 (0.42, 0), 27 (0.32, 0) | 44.1 | 0.85/0.85/0.83/0.88 |
| hC1 | plain | 1253/1267 | 9/13/11/11 | 0.12/1.46/8.42 | 0.48/4.78/35.25 | 1250 (3.45, 5), 1144 (0.93, 2), 552 (0.84, 3) | 49.0 | - |
| hC2 | plain | 1970/2012 | 36/36/40/39 | 0.14/1.48/5.37 | 0.6/4.56/20.22 | 740 (3.37, 6), 840 (2.51, 6), 1534 (2.23, 5) | 45.1 | - |
| hF1 | plain | 1383/1475 | 86/79/81/75 | 0.2/0.82/3.32 | 0.76/3.55/22.8 | 600 (3.24, 2), 959 (3.14, 4), 426 (1.73, 4) | 39.0 | - |
| hF2 | plain | 1028/1073 | 33/31/35/32 | 0.12/0.32/2.93 | 0.64/1.59/20.05 | 524 (2.43, 5), 892 (1.29, 3), 753 (0.63, 3) | 42.4 | - |


The next table distinguishes lasting divergence from a single noisy increment. Growth compares
angular spread ten inputs apart, with all four tracking throughout the window. Loss can hide the
largest changes. C60 seed 11 lost 195 frames and fitted only 23.59° of turn versus 245.18° plain.
The large post-loss separations cannot be attributed to one accepted step.

| Pass | First spread above 3° | End of window (growth in degrees) |
|---|---|---|
| F75 | - | 1157 (+1.28), 525 (+0.46), 1101 (+0.41) |
| XF | - | 1263 (+0.44), 1323 (+0.33), 495 (+0.21) |
| XFs | - | 389 (+0.28), 469 (+0.26), 921 (+0.25) |
| F2 | 704 | 705 (+2.16), 891 (+1.50), 827 (+1.50) |
| F3 | 312 | 939 (+7.14), 870 (+4.10), 445 (+3.95) |
| C60 | 121 | 160 (+3.35), 211 (+2.22), 76 (+2.04) |
| C2 | 227 | 265 (+2.74), 934 (+2.27), 1126 (+1.90) |
| C3 | 179 | 680 (+15.45), 488 (+2.72), 179 (+2.15) |
| XC | 782 | 901 (+2.63), 1041 (+1.80), 841 (+1.68) |
| XCs | - | 1094 (+0.48), 1245 (+0.40), 1150 (+0.33) |

## Support at the largest baseline splits

The strongest explanation is weak surface constraint relative to residual noise. At F3 index 895 all
six pairs split despite 846 matches. The least constrained motion combines slide with rotation mainly
about sensor Z. At C60 index 728 it is mainly slide with a Y rotation. The colour proposal supplied
26 inliers but the plain surface refinement could move away from that proposal. C3 index 673 split
with 42 inliers, none flagged fixed, only 47 ms since storage. Compare F75 and XF at their largest
splits, with higher hold and lower residual. Model age and match count alone explain little.

Background can contribute, especially to C2 (34 fixed matches at 889). The static surface proxy is
also high on some stable XF frames. No evidence supports a new crop or a blanket refusal. These are
associations after trajectories have already started to diverge, not isolated causes.

For the unperturbed run, reconstruct N correspondences at the fitted pose using the final gate and
normal dot ≥0.5. h is RMS displacement along normals per mm in the weakest motion of the
point-to-plane system. Give its sensor XYZ rotation in mrad and slide at the centroid in mm, up to
overall sign. RMS is the logged fit residual in mm. Colour gives reprojection inliers at the proposal,
centroid relative to principal point and RMS radius in equivalent pixels. Zeros without a proposal
mean no measured support. Fixed counts the tracker's static-consistent matches. Static % samples every
fifth matched point, requiring a neighbour within 1.5 mm in sensor coordinates but none within
2.5 mm after pose compensation on at least half the available references 10/20/30/40 inputs back
(minimum two references). This cannot identify all scenery. Keys counts stored keyframes before
the decision and age is ms since the latest keyframe, not the age of every matched surfel.



| Pass | Index | h | Weak rotation | Slide | RMS | N | Colour | Centre | Radius | Fixed | Static % | Keys | Age ms | Start |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| C60 | 728 | 0.135 | 1.6/-7.5/-1.4 | 0.98 | 0.327 | 747 | 26 | -35/41 | 167 | 0 | 0.0 | 305 | 47 | hint |
| C60 | 781 | 0.148 | 8.6/-9.8/-3.2 | 0.95 | 0.289 | 746 | 34 | 56/29 | 150 | 7 | 0.7 | 338 | 48 | hint |
| C60 | 457 | 0.14 | 3.8/-16.1/-5.3 | 0.84 | 0.347 | 994 | 54 | 18/-10 | 177 | 0 | 1.0 | 181 | 142 | hint |
| F3 | 895 | 0.133 | -3.0/-7.6/20.7 | 0.87 | 0.454 | 846 | 0 | 0/0 | 0 | 0 | 2.4 | 658 | 94 | velocity |
| F3 | 647 | 0.192 | -0.3/21.1/-16.7 | 0.79 | 0.457 | 686 | 0 | 0/0 | 0 | 0 | 4.3 | 465 | 95 | current |
| F3 | 436 | 0.145 | -4.6/-9.4/22.1 | 0.84 | 0.393 | 962 | 0 | 0/0 | 0 | 0 | 1.6 | 301 | 95 | velocity |
| C3 | 673 | 0.161 | -4.9/-11.1/2.3 | 0.94 | 0.543 | 881 | 42 | 126/-36 | 183 | 0 | 1.7 | 504 | 47 | hint |
| C3 | 488 | 0.138 | -3.9/-6.2/-0.1 | 0.98 | 0.54 | 953 | 33 | -145/-168 | 144 | 3 | 0.0 | 357 | 47 | hint |
| C3 | 724 | 0.156 | -1.6/-8.4/5.6 | 0.97 | 0.492 | 1060 | 65 | 158/-118 | 152 | 3 | 1.4 | 548 | 95 | hint |
| F75 | 1155 | 0.214 | 13.2/-30.6/-6.8 | 0.39 | 0.255 | 778 | 0 | 0/0 | 0 | 0 | 2.6 | 434 | 140 | velocity |
| F75 | 146 | 0.156 | -6.4/12.0/4.2 | 0.89 | 0.237 | 1031 | 0 | 0/0 | 0 | 0 | 1.9 | 49 | 141 | velocity |
| F75 | 523 | 0.179 | 8.9/-15.3/-6.3 | 0.85 | 0.25 | 828 | 0 | 0/0 | 0 | 0 | 2.4 | 178 | 141 | velocity |
| C2 | 961 | 0.135 | -5.9/-6.0/5.7 | 0.96 | 0.491 | 894 | 44 | -56/-214 | 140 | 10 | 1.1 | 280 | 47 | hint |
| C2 | 223 | 0.146 | -6.1/-12.3/2.3 | 0.93 | 0.411 | 698 | 38 | 78/-8 | 163 | 0 | 1.4 | 56 | 330 | hint |
| C2 | 889 | 0.126 | -6.2/-0.6/12.7 | 0.96 | 0.547 | 838 | 51 | -38/-228 | 117 | 34 | 0.0 | 262 | 330 | hint |
| XF | 1263 | 0.255 | 0.4/-11.2/-11.6 | 0.9 | 0.217 | 719 | 0 | 0/0 | 0 | 0 | 4.9 | 978 | 94 | velocity |
| XF | 1323 | 0.262 | -0.8/-19.6/3.4 | 0.19 | 0.285 | 942 | 0 | 0/0 | 0 | 0 | 3.2 | 1028 | 94 | current |
| XF | 1082 | 0.239 | -0.2/23.9/-0.9 | 0.35 | 0.308 | 519 | 0 | 0/0 | 0 | 0 | 8.7 | 836 | 94 | velocity |
| XC | 1034 | 0.193 | -1.9/-9.9/-12.6 | 0.92 | 0.353 | 703 | 23 | 177/-99 | 171 | 0 | 1.4 | 886 | 47 | hint |
| XC | 914 | 0.213 | 3.0/19.0/3.1 | 0.71 | 0.398 | 581 | 0 | 0/0 | 0 | 0 | 6.0 | 780 | 94 | velocity |
| XC | 509 | 0.229 | 3.1/20.2/2.8 | 0.68 | 0.456 | 566 | 22 | 23/29 | 174 | 1 | 2.6 | 425 | 141 | hint |
| F2 | 1066 | 0.152 | -3.9/-11.8/18.5 | 0.83 | 0.335 | 1045 | 0 | 0/0 | 0 | 0 | 1.4 | 333 | 141 | velocity |
| F2 | 175 | 0.175 | -1.8/20.2/-13.9 | 0.82 | 0.264 | 730 | 0 | 0/0 | 0 | 0 | 2.7 | 48 | 47 | velocity |
| F2 | 804 | 0.163 | 0.4/-14.1/21.2 | 0.8 | 0.344 | 839 | 0 | 0/0 | 0 | 0 | 0.6 | 262 | 94 | current |
| XFs | 985 | 0.249 | 0.2/-23.9/-5.3 | 0.53 | 0.256 | 699 | 0 | 0/0 | 0 | 0 | 3.6 | 329 | 94 | velocity |
| XFs | 1500 | 0.27 | -6.8/18.4/-4.3 | 0.55 | 0.29 | 805 | 0 | 0/0 | 0 | 0 | 3.7 | 504 | 94 | velocity |
| XFs | 1594 | 0.212 | -3.1/-2.8/8.0 | 0.96 | 0.227 | 865 | 0 | 0/0 | 0 | 0 | 3.5 | 537 | 94 | velocity |
| XCs | 1140 | 0.233 | -4.3/-9.8/2.0 | 0.93 | 0.437 | 507 | 32 | 15/24 | 207 | 0 | 3.9 | 475 | 235 | hint |
| XCs | 1275 | 0.192 | -5.1/-1.0/2.7 | 0.98 | 0.378 | 777 | 46 | 13/-13 | 175 | 0 | 2.6 | 534 | 142 | hint |
| XCs | 27 | 0.213 | 1.4/14.7/8.1 | 0.77 | 0.301 | 761 | 44 | -16/4 | 203 | 0 | 2.0 | 9 | 189 | hint |


## Could the tracker tell?

A live candidate is `RMS / (max(h, 0.001) * sqrt(N))`. It estimates sensitivity under independent
residuals. Depth errors are correlated, so treat this as a ranking. Positive means a step split above
0.5° in any eligible pair. Require all four tracked now and a measured baseline h after input zero.
No eligible pair counts as no measured split. These are in-sample ROC areas, with 0.5 at chance.

| Set | Positive / tested | Candidate | RMS alone | Inverse h | Fewer matches | Keyframe age | Static proxy |
|---|---|---|---|---|---|---|---|
| Turntable | 1796 / 11704 | .845 | .799 | .749 | .494 | .549 | .273 |
| Color turntable | 1336 / 5113 | .757 | .643 | .706 | .490 | .531 | .354 |
| Feature turntable | 460 / 6591 | .851 | .866 | .694 | .403 | .543 | .334 |
| Handheld | 296 / 5630 | .900 | .630 | .701 | .815 | .519 | .498 |
| All | 2092 / 17334 | .859 | .711 | .766 | .599 | .579 | .466 |

Above 0.12 it catches 202 turntable positives with 192 false alarms and 120 handheld positives
with 212 false alarms. This predicts sensitivity, not absolute error. I rejected using it to drop
frames or delay model updates. Feature keeps its original solver. The joint option has its own
evidence-based follow-without-storage decision. No additional confirmation rule was justified.

## Joint Color runs

Ported the joint path from `agent/colour-landmarks` with proposal anchoring, edge rejection,
landmark depths and robust colour rows in the geometric fit. Replay with
`--colour-geometry anchor,edge,joint --cg-tracker fit_weight=3`, substituting 8 or 32 as needed.
The comparison is of that complete option against plain tracking. It does not isolate the effect of
each stage. Capture version 2 selects the weight-3 option on plain turntable Color. Absent or
zero stays off, 1 remains anchor and edge. New passes still use 0. No user setting changed.


| Pass | Fit | Common/inputs | Lost | Rotation ° | Translation mm | Largest step splits (°, pairs) | ms | Steady RMS ° |
|---|---|---|---|---|---|---|---|---|
| C60 | j3 | 892/892 | 0/0/0/0 | 0.26/0.34/0.45 | 1.06/1.89/2.52 | 617 (0.35, 0), 749 (0.28, 0), 323 (0.24, 0) | 46.3 | 0.2/0.22/0.21/0.21 |
| C3 | j3 | 859/859 | 0/0/0/0 | 0.25/0.43/0.61 | 1.26/2.57/3.53 | 803 (0.37, 0), 206 (0.35, 0), 27 (0.2, 0) | 47.9 | 0.58/0.57/0.59/0.57 |
| C2 | j3 | 1211/1211 | 0/0/0/0 | 0.28/0.44/0.55 | 1.45/2.25/3.15 | 844 (0.6, 3), 205 (0.56, 2), 775 (0.35, 0) | 46.1 | 0.47/0.47/0.44/0.44 |
| XC | j3 | 1087/1087 | 0/0/0/0 | 0.19/0.41/0.51 | 0.8/2.03/2.68 | 374 (0.37, 0), 915 (0.36, 0), 643 (0.34, 0) | 47.7 | 0.39/0.39/0.4/0.37 |
| XCs | j3 | 1298/1298 | 0/0/0/0 | 0.53/0.75/0.94 | 2.74/3.84/4.67 | 1034 (0.72, 3), 637 (0.69, 2), 695 (0.58, 1) | 46.2 | 0.56/0.53/0.49/0.58 |
| C60 | j8 | 892/892 | 0/0/0/0 | 0.18/0.33/0.57 | 0.65/1.5/2.72 | 634 (0.55, 1), 323 (0.3, 0), 696 (0.27, 0) | 46.0 | 0.23/0.23/0.24/0.25 |
| C3 | j8 | 859/859 | 0/0/0/0 | 0.65/1.17/1.42 | 3.44/6.89/8.24 | 168 (0.36, 0), 785 (0.29, 0), 254 (0.26, 0) | 48.8 | 0.65/0.63/0.61/0.64 |
| C2 | j8 | 1211/1211 | 0/0/0/0 | 0.26/0.4/0.74 | 1.19/2.04/4.3 | 844 (1.13, 3), 229 (0.54, 3), 1108 (0.39, 0) | 45.8 | 0.55/0.58/0.58/0.59 |
| XC | j8 | 1087/1087 | 0/0/0/0 | 1.13/1.32/1.66 | 5.22/6.83/8.02 | 35 (0.73, 3), 945 (0.72, 3), 478 (0.58, 2) | 47.9 | 0.74/0.76/0.69/0.72 |
| XCs | j8 | 1298/1298 | 0/0/0/0 | 0.72/1.27/1.91 | 3.65/6.03/8.66 | 997 (1.35, 3), 629 (0.64, 2), 1101 (0.57, 1) | 46.2 | 0.72/0.73/0.79/0.73 |
| C60 | j32 | 892/892 | 0/0/0/0 | 0.47/0.68/0.87 | 1.93/3.76/4.61 | 644 (0.71, 2), 142 (0.38, 0), 696 (0.34, 0) | 45.9 | 0.3/0.3/0.31/0.35 |
| C3 | j32 | 859/859 | 0/0/0/0 | 1.08/2.01/2.19 | 6.54/11.94/12.65 | 168 (0.46, 0), 226 (0.31, 0), 64 (0.31, 0) | 48.5 | 1.35/1.26/1.34/1.34 |
| C2 | j32 | 1211/1211 | 0/0/0/0 | 1.04/1.41/1.67 | 5.45/8.12/9.75 | 197 (0.89, 3), 841 (0.76, 3), 915 (0.62, 2) | 46.2 | 0.95/1.03/0.88/0.63 |
| XC | j32 | 1087/1087 | 0/0/0/0 | 0.93/1.72/3.1 | 3.0/7.75/14.85 | 889 (2.32, 3), 357 (1.09, 3), 633 (0.67, 4) | 48.1 | 1.86/1.59/1.81/1.96 |
| XCs | j32 | 1298/1298 | 0/0/0/0 | 0.46/1.52/2.14 | 2.36/6.2/10.52 | 1025 (1.88, 4), 629 (1.03, 3), 1111 (0.85, 5) | 46.1 | 1.02/0.85/1.2/1.11 |


All five original steady RMS values improved at weight 3. Fitted total travel nevertheless depends on
weight. C2 gave 217.92° plain and 314.63 / 316.02 / 319.20° at 3 / 8 / 32. C3 gave 676.91°
and 712.23 / 717.47 / 721.72°. The earlier colour-landmarks study measured C2 at 0.9878
of reference at 3 and 0.9923 at 8. This round did not independently verify ground truth.
Check accumulated angle and surface alignment against an independent reference, also under uneven
motion, before considering a default. Higher weights buy no additional tracked pictures here.

### Time per picture

Unperturbed median processing ms using the same combined binary, without baseline correspondence
logging. The runs were sequential at low priority on a shared laptop. Idle conditions were not
verified, so the 5 ms budget remains unconfirmed. The largest observed median increase was 3.9 ms.

| Pass | Off | 3 | 8 | 32 |
|---|---|---|---|---|
| C60 | 44.2 | 46.2 | 45.6 | 45.7 |
| C3 | 45.3 | 49.1 | 47.5 | 47.6 |
| C2 | 43.7 | 47.0 | 45.8 | 47.6 |
| XC | 45.8 | 47.6 | 47.6 | 48.5 |
| XCs | 43.9 | 45.9 | 46.0 | 45.9 |

## Finished outputs

Unperturbed against plain. Off matched all 14 pose, state and keyframe logs field for field and
all 14 finished PLY files by SHA-256. Thus the Feature and handheld rows above also describe
the unchanged paths. Changed counts pose differences over all rows. Large means above 3° or 10 mm
where both track. Status counts tracking availability changes, grouping slow with tracking.
Δ columns give median / p95 / maximum where both track. Followed counts joint follow-only verdicts.
Cloud RMS is local quadratic surface scatter over 2 mm neighbourhoods with at least 16 points,
up to 10,000 sampled centres (seed 42), rejecting narrow patches. It includes background.
Some clouds get rougher, including C3. Point counts and scatter cannot certify correct placement.


| Pass | Fit | Changed | Large | Status | Δ° | Δmm | Followed | Points | RMS p50/p90 mm |
|---|---|---|---|---|---|---|---|---|---|
| C60 | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 4479914 | 0.77568/0.84634 |
| C60 | j3 | 891 | 713 | 34 | 3.806/8.141/13.824 | 21.69/39.77/70.58 | 0 | 4509232 | 0.78388/0.84771 |
| C60 | j8 | 891 | 711 | 34 | 3.956/8.219/13.9 | 22.35/40.93/70.64 | 0 | 4478740 | 0.78486/0.8484 |
| C60 | j32 | 891 | 713 | 34 | 3.877/8.131/13.977 | 22.1/39.24/69.03 | 0 | 4437481 | 0.78323/0.84718 |
| F3 | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 5322728 | 0.7486/0.83337 |
| C3 | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 5132270 | 0.7424/0.83156 |
| C3 | j3 | 858 | 846 | 0 | 20.833/36.158/37.329 | 121.04/213.53/221.03 | 0 | 4445216 | 0.76011/0.84023 |
| C3 | j8 | 858 | 848 | 0 | 23.896/41.427/43.712 | 138.27/244.0/250.89 | 0 | 4425323 | 0.75564/0.8385 |
| C3 | j32 | 858 | 848 | 0 | 25.782/45.369/48.136 | 150.52/266.9/274.62 | 0 | 4623712 | 0.75541/0.8378 |
| F75 | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 5432203 | 0.78516/0.84824 |
| C2 | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 3022121 | 0.7645/0.84071 |
| C2 | j3 | 1210 | 1200 | 0 | 36.869/96.996/100.249 | 208.08/463.47/470.84 | 0 | 3692542 | 0.75582/0.83926 |
| C2 | j8 | 1210 | 1200 | 0 | 37.465/98.253/101.525 | 211.29/467.93/475.35 | 0 | 3671253 | 0.75345/0.8375 |
| C2 | j32 | 1210 | 1201 | 0 | 38.062/101.772/105.191 | 214.73/479.51/486.69 | 0 | 3705737 | 0.75568/0.83821 |
| XF | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 5032381 | 0.79085/0.85412 |
| XC | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 5310756 | 0.78843/0.85344 |
| XC | j3 | 1086 | 1035 | 0 | 8.909/12.824/13.502 | 43.47/77.49/80.61 | 0 | 4442949 | 0.77052/0.84875 |
| XC | j8 | 1086 | 1035 | 0 | 9.286/13.62/14.255 | 45.2/82.12/85.63 | 0 | 4585895 | 0.77415/0.84859 |
| XC | j32 | 1086 | 1063 | 0 | 12.588/17.613/19.447 | 58.65/102.33/106.73 | 0 | 4932957 | 0.77912/0.85112 |
| F2 | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 3358683 | 0.75607/0.83879 |
| XFs | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 3570047 | 0.77531/0.84806 |
| XCs | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 3672961 | 0.77567/0.84861 |
| XCs | j3 | 1297 | 896 | 0 | 4.086/5.114/5.397 | 18.96/27.45/28.84 | 0 | 3569650 | 0.77113/0.84787 |
| XCs | j8 | 1297 | 889 | 0 | 4.623/5.794/6.147 | 22.57/31.52/32.68 | 0 | 3536859 | 0.7694/0.8472 |
| XCs | j32 | 1297 | 910 | 0 | 4.72/7.518/7.837 | 27.95/36.49/38.08 | 0 | 3573746 | 0.76982/0.84694 |
| hC1 | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 2159318 | 0.50533/0.74512 |
| hC2 | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 1875630 | 0.54508/0.77186 |
| hF1 | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 1738543 | 0.5242/0.75548 |
| hF2 | off | 0 | 0 | 0 | 0.0/0.0/0.0 | 0.0/0.0/0.0 | 0 | 1670307 | 0.60335/0.78467 |

## Verification

Ran `cargo test --release --no-fail-fast -p scancraft-slam -p scancraft-color -p scancraft-pipeline -p scancraft -- --skip discovery`
with serial tests. Final combined run had 1,655 passes, 77 ignored, two filtered and one failure.
The handheld Feature test `track_again_after_a_check_on_a_tracked_again_pass_keeps_the_link`
reported that session 1 was still open. It passed in the earlier suite and in three consecutive
isolated release reruns. The cause remains unconfirmed. No Track Again code changed.

The parser, version mapping, simulator capture and two replays per version, landmark depth,
ambiguous spin, contradictory colour and exact geometry-only tests passed. An earlier solver test
caught different rounding on a plane without colour. The no-terms API now calls the legacy solver
directly. The recorded-data comparison used the experimental binary before this API correction
and before pinning version 2 to weight 3. Those runs passed explicit weights for joint fits and
used the legacy path for off. No scanner was opened.

## After the join: checked against the stickers (branch `agent/joint-color`)

The study above could only say how well runs repeat. The five Color recordings also show marker stickers
on the turntable. Color tracking does not look for them, so their positions give an independent true turn
(261 to 911 degrees per pass; scripts and recordings are private). Position is the mean distance of twelve points on
the object from their median place, in mm. Turn is measured turn / true turn.

Mean over the five passes, all four depth seeds (the last two rows two seeds, 0 and 11):

| Fit | Median | 95 % | Worst pass, 95 % | Largest | Turn error | Lost pictures |
|---|---|---|---|---|---|---|
| plain Color (today) | 12.33 | 26.16 | 67.57 | 74.09 | 12.10 % | 284 |
| joint, weight 3 | 1.00 | 2.13 | 4.46 | 5.51 | 0.57 % | 0 |
| **joint, weight 8** | **0.77** | **1.81** | **2.40** | **3.19** | 0.28 % | 0 |
| joint, weight 32 | 1.11 | 2.43 | 4.09 | 5.34 | 0.19 % | 0 |
| joint, weight 3, `given-depths` | 0.97 | 1.82 | 2.56 | 3.39 | 0.24 % | 0 |
| joint, weight 8, `given-depths` | 1.46 | 3.58 | 6.08 | 6.62 | 0.80 % | 0 |

Weight 3 repeats best but always the same way short: it reads C2 and C3 1.2 % short of their turn, which
ends C3 8.4° off after two turns. Weight 8 leaves 0.9 % and 0.4 %. It is not best everywhere: weight 3 is
better on XC and XCs (95 %: 1.49 and 1.27 mm against 2.00 and 1.84 mm). Version 2 therefore means weight 8.

The joined version (this branch on top of `agent/combined-1228`), depth as recorded:

- Plain Color gives the poses of the version before the join on C2 and XC, to the last printed digit.
- Weight 8 gives the poses of the study's own build on C2 and XC, to the last printed digit.
- With the rules a new Hybrid pass uses today (fringes followed through the movement, weak fringes kept,
  one layer), which the recordings did not have:

| Pass | Plain Color: 95 % mm, turn, lost | Joint, weight 8: 95 % mm, turn, lost |
|---|---|---|
| C60 | 9.34, 0.9996, 34 | 0.61, 0.9995, 0 |
| C2 | 64.87, 0.6719, 0 | 2.34, 0.9915, 0 |
| C3 | 23.27, 0.9355, 0 | 2.07, 0.9965, 0 |
| XC | 8.17, 0.9852, 0 | 1.97, 0.9993, 0 |
| XCs | 3.97, 0.9860, 0 | 1.60, 0.9985, 0 |

Not covered: an object with little print or colour, uneven turning, a live scan. All five recordings show
objects with print on a turntable that turns evenly.

**Open, found after the join: a pass without usable print is lost.** Five turntable passes recorded in Feature, replayed as
Color with the joint fit, are lost almost from the first picture to the last (plain Color loses none of them). The driver
switches the white light on in Color and off in Feature, so the colour pictures of these five are nearly black (mean
brightness 6-8 of 255, against 66 and 71 in two of the Color passes): no print to match, and shape alone does not pass the joint fit's check. A
real Color pass is lit, but a plain part gives as little print. Before this goes into a build, such a pass has to be tracked by
shape as today. **Fixed in capture version 3** (f86d5a5c, option `shape-fallback`): none of these five loses a picture any more and
their turn is as even as in Feature (0.47-3.30 degrees rms); the five Color passes give the same poses as before. A lit pass whose first colour picture comes late had a similar fault, found in the simulator; its fix is on
`agent/joint-everywhere` (20a8a0a9).

## After the review of the switch (capture version 4)

A review of the switch to version 3 found four faults. All four hold. The fixes are capture **version 4**,
which new passes and Track Again now use. Versions 0 to 3 keep their rules, so recorded passes replay as
before. **Everything here is from the simulator**: no private recording, scanner or window.

Scene unless said otherwise: a printed vase on the platter's axis, support taken away, 1.5 degrees per
picture, 300 pictures. Its shape shows no turn at all, so this is a worst case. "Wrong keyframes" are
stored pictures more than 3 degrees off. Dark stretches start at picture 30.

**F1, print lost: the pose was guessed and fused.** A picture without usable print was placed by shape
alone, and after five such pictures the colour map was founded anew at that guess. In version 4 this
ends once colour has led the pass (two placed pictures with an anchor-quality estimate). From then on the
joint fit judges such a picture and places it only where the measurements pin the pose.

| Dark pictures | Version 3: worst degrees / wrong keyframes / lost | Version 4 |
|---|---|---|
| 4 | 9.3 / 262 / 0 | 0.9 / 0 / 226 |
| 5 | 10.8 / 262 / 0 | 0.9 / 0 / 227 |
| 30 | 48.3 / 236 / 0 | 0.9 / 0 / 230 |
| a 150 degree stretch in every turn | 154.9 / 79 / 0 | 0.9 / 0 / 175 |

Version 4 has version 2's figures in these scenes. **The price:** a lost picture here does not come back.
On this faint print, four dark pictures end the pass, where version 3 carried on 9 degrees off. With
full-contrast print 4 and 5 dark pictures lose 3 and 4 pictures and the pass goes on. A shaped part with
a blank side was judged by the joint fit too, whose test by shape alone is strict. On recordings that
cost a game controller most of its pictures; the next section changes it.

**A pass that starts on a blank side is not fixed, and on this part cannot be.** Before the first print
the pictures are placed at "no motion", and the turn made in that time cannot be seen on a round part.
From the first joint fit on there are no wrong keyframes (version 3 had 30 in one such scene). The review
proposed dropping shape-only pictures there. Not done: a pass with no print at all (the five Feature
recordings replayed as Color) is placed by exactly those pictures, and nothing says yet whether print
will come. The review's other step, keeping shape pictures from founding a new colour map, is left out
too: it is what kept colour from ever taking over in that scene.

**F2, print that comes and goes.** Every other picture dark: version 3 ran 28 joint fits and ended up to
180 degrees off. Two changes: the end of shape placing above (the two estimates need not be in a row),
and, before that, one anchor-quality estimate is enough to go back to colour, since the joint fit still
has to decide the pose. Version 4: at most 2.6 degrees, no lost picture, also when it flickers from the
first picture.

**F3, Resume after a turn.** Confirmed with full-contrast print: 47 of 125 matches support the right pose,
where 51 are needed, and no motion is known to check against. It is so in version 2 as well. Version 4
takes a second picture that agrees (within 4 degrees and 8 mm, both with a strong colour pose resting on
matches that moved). With 5 or 8 missed pictures (12 with the vase 40 mm off centre) one picture is lost
instead of the whole pass. Longer gaps and faint print stay lost. No wrong return in 24 combinations of
gap (3 to 40), print and position. The same rule acts after any loss that leaves no motion to check
against. The review's idea of matching more stored keyframes was not tried: the older ones are further
from the present view.

**F4, tests.** `colour_geometry.rs` has a test with the pose error for each of F1 to F3, and tests for the
three version-3 rules nothing guarded (two good pictures, the tracker told that a picture is shape-only,
the estimator told that the pass is locating). Six rules were removed one at a time; each time at least
one test failed. In the app, a new pass is now replayed with the platter hidden and must run a joint fit,
and Track Again of a version-0 recording must judge by the joint fit.

## Checked on the recordings: a part whose shape holds goes on by shape (still version 4)

The ten turntable recordings were replayed on the original PC. As first built, version 4 gave version
3's poses on nine of them and lost 7 pictures on F3: one estimate out of a nearly black colour picture
was enough to go back to colour. Then the print of the five lit recordings was taken away for a while, by
blackening the colour pictures for the tracker only (60 of every 400 from picture 150 on). The jar (C2,
C3, C60) is round, the controller (XC, XCs) is not. Lost pictures / 95 % position error against the
stickers in mm / largest turn error in degrees:

| | Version 3 | Version 4 as first built | Version 4 now |
|---|---|---|---|
| C2, jar, 1211 pictures | 0 / 22.5 / 20.3 | 1056 / 0.42 / 0.4 | 1056 / 0.42 / 0.4 |
| C3, jar, 859 | 0 / 38.4 / 34.8 | 704 / 0.94 / 1.1 | 704 / 0.94 / 1.1 |
| C60, jar, 892 | 0 / 4.98 / 2.3 | 737 / 0.33 / 0.4 | 737 / 0.33 / 0.4 |
| XC, controller, 1087 | 0 / 1.93 / 2.2 | 855 / 1.78 / 1.4 | 0 / 1.71 / 1.8 |
| XCs, controller, 1298 | 0 / 2.75 / 2.1 | 1143 / 0.53 / 0.6 | 0 / 1.75 / 1.7 |

Dropping is right for the jar and wrong for the controller. What changed:

- **Which part may go on by shape.** Every picture the joint fit decides also says how well the surface that
  moved holds the pose: the information of the direction it sees least, as a share of the best-seen one.
  In the median of the pictures so far (from the 30th on) that is 0.005 to 0.014 on the jar and 0.026 to
  0.051 on the controller. Above 0.02 the pass goes on by shape while the print is away. Two parts are few
  to set a limit from: a part in between is dropped or carried on depending on its first pictures.
- **Only what moved places such a picture**, and only that counts for its support and for the
  contradiction check. With the still background in, a simulated part followed the table at "no motion"
  and ended 29 degrees off. A picture whose own surface does not hold it (below 0.01) is dropped.
- **The colour map goes on growing** from the pictures its shape placed, unless their own colour pose
  disagrees by more than 0.75 degrees or 3 mm, and is no longer founded anew. Before, the views went
  stale: on XC colour found 23 and 24 matches right after the dark stretch, 25 are asked for, and then
  the part had turned away.
- **One estimate is enough to go back to colour** (F2) only when colour placed one of the last five pictures.

With 6 dark pictures in every 250 the controller loses none and the jar 8, 9 and 3. With 600 dark pictures
in a row it loses 0 and 4, at most 2.5 degrees and 3.7 mm off (version 3: none, 3.3 degrees, 3.4 mm). Without blackened
pictures all ten recordings are placed completely, with version 3's figures.

Open: the jar comes back only when it again shows one of the newest colour views, so a long stretch
without print still costs most of the pass.

## After the review of going on by shape

Scenes: the review's square box (56 x 56 x 80 mm, print on it, support taken away, camera at 170 mm)
and its round vase with white depth noise. The box is in the simulator now (`MockMotion::vase_box_mm`).
All changes act in version 4 only; versions 0 to 3 take none of the new paths. No new capture version.
The limits 0.02 and 0.01 are unchanged.

**F1, the box came back 90 degrees off: confirmed** (here 91 and 179 degrees). Once colour has led, a
lost pass now comes back only through its colour, whatever found the place:

- A lost pass is not placed by shape any more, so the estimator gives colour its say again. Without this a
  pass lost after shape pictures could never return: no colour pose was ever asked for.
- Every return needs colour matches of what moved: more than chance would support (the bar the joint fit
  already uses for a pose it did not foresee), or two pictures that agreed (F3 of the first review).
  The review's "at least `still_min`" was not enough: after shape pictures the box came back 89 degrees off
  on 10 matches of 40 (chance bar 21), 32 wrong keyframes.

**F2, a roughly measured round part "held its turn": confirmed** (58 degrees off at 0.8 mm). The 0.02
limit is right for the noise it was measured at, but it cannot do the job alone: the information it reads
also counts noise. Added beside it: every third picture the joint fit decides, a fit by shape alone starts
where the part stood at least 3 degrees or 5 mm earlier and has to find its way back. In the simulator a
shaped part (box, desk pieces) leaves 0.02 to 0.1 of that way in the median and the round vase 0.99 to 1.07
at 0, 0.5 and 0.8 mm noise; the limit is half. Ten tries are needed, so 30 decided pictures as before
(the separate 30-picture count is gone). About 3.4 ms per try, 1 ms per picture on average.

**F3, rules without a test: confirmed.** Each now has one that fails with the rule removed (checked one at
a time): the per-picture gate, the 30 pictures, the still background in the contradiction check, map growth
from shape pictures, its agreement check, no usual support from shape pictures, the window for going back
to colour, two pictures before colour leads.

**Also fixed (the review's side note):** the first picture after Resume was still judged by the shape
history from before the pause.

**The price.** A shaped part that is lost while its print is away now waits until colour recognises it.
The box at 2 degrees per picture, dark for 60 pictures, lost 155 to 169 of 230 pictures: it is found
again when a side the colour map knows comes round. Version 3 follows such a box face-on by velocity and
loses nothing (measured by the review); version 4 drops the face-on pictures, whose surface does not hold them.

**Replayed on the recordings (2026-12-28, original PC, commit `c239da50`).** The ten turntable recordings: 0 lost
pictures and the figures of the previous section, unchanged. Colour taken away from picture 150 on ("dark / every"),
lost pictures and p95 / largest distance to the stickers' pose, before this change and now:

| Recording | dark / every | before | now |
|---|---|---|---|
| controller (XC, 1087) | 60 / 400 | 0, 1.71 mm | 0, 1.71 / 2.44 mm |
| controller | 6 / 250 | 0, 1.82 mm | 0, 1.82 / 2.57 mm |
| controller | 600 at a stretch | 0, 1.99 mm | 0, 1.99 / 2.82 mm |
| controller, slow (XCs, 1298) | 60 / 400 | 0, 1.75 mm | 0, 1.75 / 2.09 mm |
| controller, slow | 6 / 250 | 0, 1.08 mm | 0, 1.08 / 1.89 mm |
| controller, slow | 600 at a stretch | 4, 3.60 mm | **542**, 0.64 / 0.82 mm |
| jar (C2, 1211) | 60 / 400 | 1056, 0.42 mm | 1061, 0.41 / 0.53 mm |
| jar | 6 / 250 | 8, 2.54 mm | 20, 2.56 / 2.97 mm |
| jar (C3, 859) | 60 / 400 | 704, 0.94 mm | 707, 0.86 / 1.12 mm |
| jar | 6 / 250 | 9, 2.05 mm | 13, 2.05 / 2.57 mm |
| jar (C60, 892) | 60 / 400 | 737, 0.33 mm | 737, 0.33 / 1.29 mm |
| jar | 6 / 250 | 3, 0.70 mm | 3, 0.70 / 1.17 mm |

So the controller passes the return test. The slow controller went on by shape through all 600 dark pictures; when
colour came back it did not agree with the place reached, the pass was lost and no known side recognised it before the
recording ended. Before, it went on from there up to 3.7 mm off. The jar's losses in the short gaps are a little longer,
because it now returns only by colour. One object of each kind; no square box was recorded.
The review's jar with a flat lug is unchanged.

## A pass with a found platter: a loss ended it

A second review of `c239da50` found, and a test confirmed, that "only colour brings a led pass back" also acted where the
tracker gets no colour matches: with a found platter (`Cropped`) the joint fit is not used. On the simulator none of the
27 pictures after a loss was placed; versions 1 to 3 place all 27. None of the replays above could show it: on all ten
recordings no platter was found.

The rule now acts only where the joint fit does. `a_loss_does_not_end_a_pass_with_a_found_platter` fails on the old code
and asks for more: on such a pass version 4 places every picture exactly as version 3 does (strong and weak print).

Open, both low, by reading only:
- Continue Pass starts with an empty colour map, so until colour has led again (two pictures) version 4 goes on by shape as
  version 3 does. A square box that is lost in that time can come back 90 degrees off.
- A part that shows a shaped side and then a long round one without print keeps "its shape holds": pictures placed by shape
  alone add nothing to that history. Only the check on each picture's own surface stops it.

### The five turntable recordings of 2026-12-15

They were replayed because their capture records name a turntable region. In the replay no platter is found either (the log
shows the joint fit at work), so **the case above is checked on the simulator only**. The table was turning in all five, which
the colour pictures show, but the depth range of that build cut the object away and the white light was off: most of the
depth is the still background. A placed picture counts as wrong below when its pose has turned less than 10 degrees after the
table must have turned 20 (a cautious rate read off the pictures: 3 degrees per second for the boxes, 1.5 for the jar).

| 3 075 pictures | placed | wrong at least |
| --- | --- | --- |
| before (options off) | 3 075 | 2 242 |
| version 3 | 2 607 | 1 322 |
| version 4 | 1 909 | 1 045 |

Version 4 loses more pictures here than version 3 (a1, a2, b1), and that is no fault: hardly any pose is right in any
version. The jar of a4 is the exception, with 177 against 51 pictures standing still. The platter fix changes no pose in the
five.

Still open: when the object is outside the depth range and a wall is inside it, a Color turntable pass is placed on the wall.
