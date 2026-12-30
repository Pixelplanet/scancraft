# Check Pass order and colour matching

## Frozen criteria

**Good enough (copy into the report and commit before the first number):** (1) C3, XC, XCs, all eight seeds: the full Check Pass is at most 5 % worse at median and 95 % than the drift check alone, and no picture is more than 1 mm worse than live.
(2) Passes left alone by the drift check alone are not worse after the full Check Pass (0.05 mm at the median, 0.1 mm at 95 %). (3) Every order is reported, also the losing ones. (4) At most 60 s for 1 000 stored frames on this laptop, or say what costs the time.
Do not move a limit until a pass gets through. If one is not met, say which.

## Part 2: which patch lines the pictures up better

You found that the earlier 11 x 11 centre-weighted patch gives 0.33 / 0.54 mm on `HH_PRINT` where today's 13 x 13 uniform one gives 0.65 / 0.89, and that `HH_PRINT` misses its factor of two because of that. So one test is red. Measure both (and at most two more, for example 13 x 13
weighted) in closure's two callers on C3, XC, XCs with seeds 0, 11, 29, 53, then the winner once on 7, 17, 41, 71. Change it only if it is better or equal on every recording at the 95 % error (5 % slack) **and** turns the test green. Otherwise say so and propose
what the test should ask instead; do not edit its limit. Live tracking uses the same helper: leave live tracking as it is unless you can show the same gain there with the live scoring you used before.

## Patch comparison

Both closure call sites used the same patch for a trial. Live matching stayed uniform in every trial.
These are drift-only median / p95 in mm. U is uniform 13 × 13. The other columns use Gaussian weights with the indicated pixel sigma.

| Run | U | 11 × 11, 1.7 | 13 × 13, 2.0 | 13 × 13, 2.5 |
|---|---|---|---|---|
| C3-0 | 0.353/0.588 | 0.293/0.526 | 0.378/1.113 | 0.387/1.085 |
| C3-11 | 0.335/0.666 | 0.292/0.578 | 0.408/1.097 | 0.425/1.133 |
| C3-29 | 0.325/0.593 | 0.272/0.504 | 0.372/1.161 | 0.385/1.167 |
| C3-53 | 0.326/0.553 | 0.281/0.493 | 0.414/1.074 | 0.420/1.115 |
| XC-0 | 0.586/1.207 | 0.548/1.204 | 0.450/0.942 | 0.450/0.942 |
| XC-11 | 0.614/1.102 | 0.514/1.122 | 0.448/0.955 | 0.448/0.955 |
| XC-29 | 0.571/1.069 | 0.540/1.102 | 0.449/0.979 | 0.449/0.979 |
| XC-53 | 0.566/1.149 | 0.509/1.114 | 0.444/0.971 | 0.444/0.971 |
| XCs-0 | 0.478/0.859 | 0.397/0.754 | 0.447/0.565 | 0.447/0.565 |
| XCs-11 | 0.605/0.843 | 0.459/0.743 | 0.442/0.571 | 0.442/0.571 |
| XCs-29 | 0.496/0.712 | 0.465/0.708 | 0.451/0.578 | 0.451/0.578 |
| XCs-53 | 0.501/1.058 | 0.501/1.136 | 0.447/0.572 | 0.447/0.572 |

None could replace U. The 11 × 11 patch passed 11 of 12 comparisons but raised XCs-53 p95 by 7.37%. Both weighted 13 × 13 patches failed on all four C3 seeds. U alone advanced to the held-out seeds. No patch, live tracker or test limit changed.

Earlier HH_PRINT runs started at 1.396/1.646 and ended at 0.645/0.886 with U and 0.333/0.543 with 11 × 11. The latter cleared the factor of two, but failed the recording rule. I would test sub-millimetre p95 and at least a halving of the median on this fixture, retaining the existing surface, determinism and cancellation checks and a separate real-scan p95 gate. That is a proposed change, not a pass under the current rule.

## Decision and reproduction

Use shape then drift on handheld scans. On a scan with pictures and resolved turntable motion, decline a moving shape proposal when shape reports sparse free-space evidence or a flat rotational ambiguity. Check drift directly on the original poses and pictures in that case. Discards derived from the rejected fit go with it. A discard-only decision remains available. Passes without pictures keep their shape check.

This is a conservative choice. On C3-29 the median / p95 was 0.325/0.593 mm with D, 0.438/1.431 with SD, 0.668/1.782 with DS and 0.436/1.252 with DSD. Reversing the order or adding a third check did not solve it. On XC-0 the choice gives up a real gain from SD (0.450/0.942 instead of 0.586/1.207). The warning alone cannot tell a good fit from a bad one. C2-0 shows why the veto also matters where no return is proven. Its original shape fit set aside 119 frames and increased median error by 0.288 mm. C3-dark gained 0.180 mm at p95. On both, the guarded input to D is unchanged.

Run either command with a separate output directory. Both use the same Check Pass worker as the card. The stored path uses the saved tracking log and stored frames and needs no raw recording. Neither command accepts a result into the project.

```text
scancraft --replay-pass PROJECT ID --check-stored --out RESULTS
scancraft --replay-pass PROJECT ID --check-pass --out RESULTS
```

The output `check-pass-ID.json` includes the elapsed worker time, both decisions, frame identity, device time where available, old and new transforms, surface displacement, turn and both discard flags. Use `--after-pass` separately for the existing drift-only tool. The experiment used a local probe to capture intermediate transforms and test alternatives, including the same private seed injection as the earlier drift work. The CLI runs the production policy. For the replay comparison the colour geometry override was `anchor,edge,joint,shape-fallback,shape-until-led,return-confirm`.

## What happened on HC1

Stored and replayed trajectories and the D, SD and DSD outputs matched frame for frame. The order explains the discrepancy. D accepted a correction with 65 loops. After shape, 56 remained and the hidden-loop check rejected a further correction. With D first, shape still moved the pass and the second D failed on hidden loops with 59 loops. The original SD result moved 825 of 834, set aside four and reported 38.23 mm / 17.24° maximum.

The end contains both a rescue and a bad placement. I matched image features independently using reciprocal SIFT matches with a 0.75 ratio, retaining features with measured depth within four pixels at each end. I back-projected with colour calibration and compared the median distance between corresponding points under the different poses. Stored picture pairs cover the tail. For the largest turn and the exact maximum displacement I used the original time-paired colour exposures because there is no saved picture on that exact keyframe. The frame at 297005 ms pairs with colour at 297008 ms. These are correspondences, not surveyed ground truth. They use independent texture but share the depth measurements.

| Stored indices | Matches | Live mm | D mm | SD mm | DS mm |
|---|---:|---:|---:|---:|---:|
| 795–796 | 20 | 4.427 | 4.426 | 14.498 | 21.252 |
| 796–797 | 54 | 5.656 | 5.656 | 9.179 | 27.392 |
| 796–800 | 36 | 4.184 | 4.184 | 14.979 | 22.206 |
| 821–829 | 16 | 8.025 | 8.025 | 0.931 | 2.088 |
| 823–829 | 17 | 11.560 | 11.560 | 0.585 | 0.723 |
| 823–832 | 21 | 9.781 | 9.781 | 0.583 | 0.666 |
| 824–832 | 25 | 9.431 | 9.431 | 0.884 | 0.914 |
| 829–832 | 36 | 2.301 | 2.301 | 0.585 | 0.616 |

The two maxima belong to different frames. **Keep the 38.23 mm move on 832** (8.86°). It restores agreement with earlier pictures, including 823 and 824. **Set aside 796**, the 17.24° turn (28.44 mm). Its texture disagrees on both sides.

Frame 796 turned 12.83° away and 11.17° back between consecutive poses after shape, against 0.81° and 1.00° before. Do not assign it an interpolated place. The handheld guard sets aside a newly introduced reversal only within one session, across three kept frames spanning at most 200 ms. Both legs must exceed 8°, four times the larger original step and twice the new end-to-end turn. These are conservative engineering heuristics based on the observed failure. They do not prove every other correction. In particular 798–800 also worsened (34 matches, 1.879 to 6.642 mm). The guard cannot detect a whole group moving together incorrectly.

## Distance and illumination

C60 and C2 returned before the pair fitter. With 44 and 58 usable views respectively they had no eligible return. A candidate needs at least nine view intervals, at most 30° direct separation, at least 60° travelled and travel at least three times direct separation. Direct separation includes the shift of the view centre. Forcing only the neighbouring tests gave the following results. Feature counts are medians at the two ends of the candidate pairs, after filtering.

| Pass | Features | Median matches | Pairs reaching 10 matches | Accepted neighbours |
|---|---:|---:|---:|---:|
| C60 | 130 / 126 | 23 | 108 / 117 | 99 / 117 |
| C2 | 163 / 164 | 25 | 152 / 167 | 136 / 167 |

The logged zero is not a measurement of neighbouring match failure. A successful neighbour does not prove a return, so I left the selection and acceptance gates intact. On F2, F3, F75, XF and XFs the median matches really were zero. None of the 155, 343, 156, 473 and 212 neighbouring pairs respectively reached ten. This is a colour-picture diagnostic and says nothing about Feature tracking quality.

Only after an unsuccessful check with zero turn links, sample up to seven evenly spaced colour pictures. With at least three decodable samples and a majority below mean grey 16/255, show “The colour pictures are too dark to check for drift.” Successful corrections take precedence. No lamp or driver change.

## Results under the selected rule

All 24 seeded turntable runs had a moving shape result with a sparse or ambiguity warning. The selected result is the D column in each case. This gives 24/24 against both the 5% comparison and the 1 mm limit. The tightest paired increase was 0.986 mm on XCs-17. All eight C3 runs fail under each unconditional combined order. For the sticker controls left unchanged by D, the selected path also leaves the trajectory unchanged, including C2 and C3-dark. The 0.05/0.1 mm tolerances hold there.

These are results selected from measured stage outputs using the recorded motion and the shape warning on each run. They are not a second run of the held-out seeds with a new binary. No stereo or tracking setting was tuned on the held-out runs. The unlabelled handheld cases cannot establish the same no-regression claim. HC2 and HF1 discard 27 frames each without moving the others. HF2 has different saved and replayed trajectories. A set-aside is reversible, but loses coverage in the result. There is no independent proof of the accuracy of those decisions here.

## Order comparisons

D checks drift on the stored trajectory. S checks shape. Read sequences left to right. DS is the intermediate result before a possible last D. If D made no change, DS equals S and DSD equals SD. A last D on identical input can be reused. The probe also ran redundant checks for diagnosis. S and D together use the same frame and picture updates as the app. No user project was updated.

Each cell after Live gives **median / p95 / largest paired increase over live**, in mm. A negative last value means every scored picture improved. The last column counts stored frames set aside in SD / DS. A drift check does not discard frames. Lost counts are from tracking, before any check. The dark rows replay the interrupted-light condition. The four development seeds are 0, 11, 29 and 53. The others are held out.

For each tracking or slow row, transform the reference points using the sticker angle and estimated pose, then average the distances to their respective trajectory medians. Use actual corrected poses on stored rows, otherwise interpolate the correction at the platter centre and slerp its rotation over device time, clamping at the ends. Exclude exact rows set aside by that arm. Pair by device time for the increase. This scores the trajectory, not surface completeness.

| Run | Lost | Live | D | SD | DS | DSD | Aside |
|---|---|---|---|---|---|---|---|
| C2-0 | 0 | 0.549/2.344 | 0.549/2.344/+0.000 | 0.838/2.187/+2.132 | 0.838/2.187/+2.132 | 0.838/2.187/+2.132 | 119/119 |
| C2-dark | 1061 | 0.160/0.405 | 0.160/0.405/+0.000 | 0.160/0.405/+0.000 | 0.160/0.405/+0.000 | 0.160/0.405/+0.000 | 0/0 |
| C3-0 | 0 | 1.308/2.069 | 0.353/0.588/+0.201 | 0.390/1.145/+1.507 | 0.766/1.908/+2.294 | 0.766/1.908/+2.294 | 0/0 |
| C3-11 | 0 | 1.265/2.062 | 0.335/0.666/+0.297 | 0.447/1.165/+1.037 | 0.733/1.925/+2.402 | 0.457/1.328/+2.204 | 0/0 |
| C3-29 | 0 | 1.302/2.146 | 0.325/0.593/+0.413 | 0.438/1.431/+2.323 | 0.668/1.782/+2.039 | 0.436/1.252/+1.483 | 0/0 |
| C3-53 | 0 | 1.515/2.559 | 0.326/0.553/+0.304 | 0.435/1.093/+2.623 | 0.793/1.894/+4.337 | 0.454/1.183/+1.756 | 0/0 |
| C3-dark | 707 | 0.409/0.863 | 0.409/0.863/+0.000 | 0.412/1.043/+1.119 | 0.412/1.043/+1.119 | 0.412/1.043/+1.119 | 0/0 |
| C60-0 | 0 | 0.415/0.613 | 0.415/0.613/+0.000 | 0.415/0.613/+0.000 | 0.415/0.613/+0.000 | 0.415/0.613/+0.000 | 0/0 |
| C60-dark | 737 | 0.151/0.329 | 0.151/0.329/+0.000 | 0.151/0.329/+0.000 | 0.151/0.329/+0.000 | 0.151/0.329/+0.000 | 0/0 |
| XC-0 | 0 | 0.891/1.973 | 0.586/1.207/+0.239 | 0.450/0.942/+0.283 | 0.446/0.950/+0.279 | 0.446/0.950/+0.279 | 0/0 |
| XC-11 | 0 | 0.908/1.990 | 0.614/1.102/+0.352 | 0.448/0.955/+0.277 | 0.447/0.957/+0.280 | 0.447/0.957/+0.280 | 0/0 |
| XC-29 | 0 | 0.878/2.041 | 0.571/1.069/+0.208 | 0.449/0.979/+0.244 | 0.450/0.963/+0.244 | 0.450/0.963/+0.244 | 0/0 |
| XC-53 | 0 | 0.846/1.985 | 0.566/1.149/+0.284 | 0.444/0.971/+0.258 | 0.441/0.964/+0.259 | 0.441/0.964/+0.259 | 0/0 |
| XC-dark | 0 | 0.663/1.711 | 0.522/1.118/+0.442 | 0.445/0.953/+0.326 | 0.446/0.949/+0.329 | 0.446/0.949/+0.329 | 0/0 |
| XCs-0 | 0 | 0.663/1.601 | 0.478/0.859/+0.710 | 0.447/0.565/+0.478 | 0.434/0.558/+0.469 | 0.434/0.558/+0.469 | 0/0 |
| XCs-11 | 0 | 0.716/1.558 | 0.605/0.843/+0.397 | 0.442/0.571/+0.236 | 0.438/0.564/+0.229 | 0.438/0.564/+0.229 | 0/0 |
| XCs-29 | 0 | 0.625/2.512 | 0.496/0.712/+0.487 | 0.451/0.578/+0.316 | 0.442/0.569/+0.313 | 0.442/0.569/+0.313 | 0/0 |
| XCs-53 | 0 | 0.712/1.687 | 0.501/1.058/+0.498 | 0.447/0.572/+0.242 | 0.439/0.570/+0.233 | 0.439/0.570/+0.233 | 0/0 |
| XCs-dark | 0 | 0.638/1.751 | 0.484/0.815/+0.386 | 0.444/0.580/+0.349 | 0.437/0.573/+0.343 | 0.437/0.573/+0.343 | 0/0 |
| C3-17 | 0 | 1.783/2.666 | 0.326/0.546/+0.261 | 0.443/1.242/+1.459 | 0.729/1.963/+2.653 | 0.489/1.312/+1.539 | 0/0 |
| C3-41 | 0 | 1.269/2.102 | 0.333/0.582/+0.220 | 0.461/1.309/+1.443 | 0.765/1.978/+2.950 | 0.455/1.235/+1.830 | 0/0 |
| C3-7 | 0 | 1.272/2.078 | 0.324/0.661/+0.190 | 0.456/1.225/+2.622 | 0.692/1.854/+2.375 | 0.469/1.263/+2.291 | 0/0 |
| C3-71 | 0 | 1.276/2.114 | 0.317/0.588/+0.210 | 1.160/2.593/+3.209 | 0.669/1.713/+2.417 | 0.669/1.713/+2.417 | 0/0 |
| XC-17 | 0 | 0.868/2.001 | 0.591/1.159/+0.249 | 0.451/0.963/+0.254 | 0.450/0.960/+0.258 | 0.450/0.960/+0.258 | 0/0 |
| XC-41 | 0 | 0.901/2.142 | 0.614/1.147/+0.343 | 0.448/0.958/+0.215 | 0.448/0.962/+0.211 | 0.448/0.962/+0.211 | 0/0 |
| XC-7 | 0 | 0.837/2.001 | 0.551/1.188/+0.256 | 0.453/0.958/+0.216 | 0.452/0.959/+0.221 | 0.452/0.959/+0.221 | 0/0 |
| XC-71 | 0 | 0.842/2.102 | 0.692/1.148/+0.367 | 0.448/0.954/+0.201 | 0.443/0.958/+0.200 | 0.443/0.958/+0.200 | 0/0 |
| XCs-17 | 0 | 0.631/2.329 | 0.629/1.051/+0.986 | 0.450/0.577/+0.228 | 0.440/0.565/+0.223 | 0.440/0.565/+0.223 | 0/0 |
| XCs-41 | 0 | 0.636/2.450 | 0.559/0.791/+0.435 | 0.445/0.578/+0.340 | 0.437/0.574/+0.332 | 0.437/0.574/+0.332 | 0/0 |
| XCs-7 | 0 | 0.775/2.075 | 0.535/0.993/+0.749 | 0.452/0.586/+0.126 | 0.437/0.580/+0.115 | 0.437/0.580/+0.115 | 0/0 |
| XCs-71 | 0 | 0.723/2.325 | 0.573/1.000/+0.590 | 0.457/0.581/+0.114 | 0.450/0.576/+0.113 | 0.450/0.576/+0.113 | 0/0 |

Across the 24 seeded comparisons the original arms met both accuracy conditions on D 24, SD 16, DS 16, DSD 16 runs respectively.

### Controls without sticker truth

Cells show the number of frames with a different pose or discard flag / total discarded. Even tiny bit changes count. Last column is the largest SD surface move in mm on a kept frame. Stored uses the saved trajectory and log, 0 replays raw input. These counts do not measure accuracy.

| Run | Stored frames | Lost | D | SD | DS | DSD | SD max |
|---|---|---|---|---|---|---|---|
| F2-0 | 421 | 0 | 0/0 | 420/0 | 420/0 | 420/0 | 122.39 |
| F3-0 | 763 | 0 | 0/0 | 761/0 | 761/0 | 761/0 | 344.66 |
| F75-0 | 457 | 0 | 0/0 | 456/0 | 456/0 | 456/0 | 10.12 |
| HC1-0 | 834 | 55 | 827/0 | 829/4 | 833/3 | 833/3 | 38.23 |
| HC1-stored | 834 | 55 | 827/0 | 829/4 | 833/3 | 833/3 | 38.23 |
| HC2-0 | 1157 | 133 | 0/0 | 27/27 | 27/27 | 27/27 | 0.0 |
| HC2-stored | 1157 | 133 | 0/0 | 27/27 | 27/27 | 27/27 | 0.0 |
| HF1-0 | 907 | 139 | 0/0 | 27/27 | 27/27 | 27/27 | 0.0 |
| HF1-stored | 907 | 139 | 0/0 | 27/27 | 27/27 | 27/27 | 0.0 |
| HF2-0 | 786 | 63 | 730/0 | 730/0 | 730/10 | 730/10 | 10.07 |
| HF2-stored | 785 | 63 | 729/0 | 732/10 | 784/14 | 784/14 | 8.27 |
| XF-0 | 1041 | 0 | 0/0 | 1040/0 | 1040/0 | 1040/0 | 8.79 |
| XFs-0 | 572 | 0 | 0/0 | 571/0 | 571/0 | 571/0 | 8.83 |

## Timing

Seconds on this laptop under variable contention. D includes its own rebuild if changed. The remaining columns break down the original SD worker. Other includes the synchronous surface rebuild, movement measurements, picture updates and probe overhead. Times exclude raw replay and project load. The final column normalises SD to 1,000 stored frames. These are individual runs, not isolated benchmarks or direct measurements of the new veto path.

| Run | Stored | D | Shape | Colour | Other | SD | SD/1k |
|---|---|---|---|---|---|---|---|
| C2-0 | 437 | 0.3 | 17.3 | 0.2 | 9.5 | 27.0 | 61.8 |
| C2-dark | 53 | 0.3 | 11.6 | 0.2 | 0.0 | 11.8 | 223.4 |
| C3-0 | 657 | 48.6 | 29.7 | 1.4 | 24.2 | 55.4 | 84.3 |
| C3-11 | 664 | 31.7 | 55.2 | 2.7 | 23.9 | 81.8 | 123.2 |
| C3-29 | 660 | 23.8 | 34.8 | 1.6 | 25.6 | 62.1 | 94.0 |
| C3-53 | 659 | 22.7 | 38.0 | 1.8 | 26.3 | 66.1 | 100.3 |
| C3-dark | 109 | 0.1 | 5.2 | 0.2 | 3.1 | 8.5 | 77.9 |
| C60-0 | 368 | 0.2 | 26.5 | 0.2 | 0.0 | 26.7 | 72.5 |
| C60-dark | 57 | 0.0 | 6.1 | 0.0 | 0.0 | 6.1 | 107.9 |
| F2-0 | 421 | 0.2 | 16.8 | 0.2 | 12.1 | 29.1 | 69.1 |
| F3-0 | 763 | 0.5 | 35.2 | 0.7 | 22.4 | 58.3 | 76.5 |
| F75-0 | 457 | 0.2 | 17.5 | 0.2 | 15.0 | 32.7 | 71.6 |
| HC1-0 | 834 | 19.2 | 40.2 | 1.7 | 17.6 | 59.6 | 71.4 |
| HC1-stored | 834 | 21.1 | 41.2 | 2.1 | 18.9 | 62.1 | 74.5 |
| HC2-0 | 1157 | 2.1 | 126.0 | 2.7 | 21.3 | 150.0 | 129.6 |
| HC2-stored | 1157 | 2.1 | 154.2 | 3.8 | 28.1 | 186.1 | 160.9 |
| HF1-0 | 907 | 2.4 | 110.2 | 2.1 | 16.1 | 128.4 | 141.5 |
| HF1-stored | 907 | 1.1 | 93.1 | 1.2 | 8.4 | 102.7 | 113.2 |
| HF2-0 | 786 | 36.2 | 137.3 | 3.5 | 20.4 | 161.2 | 205.1 |
| HF2-stored | 785 | 16.5 | 87.4 | 3.4 | 25.3 | 116.1 | 147.9 |
| XC-0 | 818 | 31.5 | 36.1 | 2.8 | 34.8 | 73.7 | 90.1 |
| XC-11 | 818 | 44.4 | 32.9 | 2.9 | 30.7 | 66.5 | 81.3 |
| XC-29 | 825 | 27.4 | 18.9 | 1.3 | 25.7 | 45.9 | 55.6 |
| XC-53 | 820 | 26.9 | 18.5 | 1.3 | 25.8 | 45.6 | 55.6 |
| XC-dark | 834 | 28.4 | 19.3 | 1.5 | 26.1 | 46.9 | 56.2 |
| XCs-0 | 533 | 14.8 | 11.1 | 0.5 | 14.1 | 25.6 | 48.1 |
| XCs-11 | 539 | 14.7 | 11.2 | 0.5 | 14.0 | 25.7 | 47.7 |
| XCs-29 | 537 | 14.5 | 11.0 | 0.5 | 14.2 | 25.7 | 47.9 |
| XCs-53 | 538 | 14.9 | 11.0 | 0.5 | 14.3 | 25.8 | 47.9 |
| XCs-dark | 541 | 15.2 | 11.7 | 0.5 | 13.9 | 26.2 | 48.5 |
| XF-0 | 1041 | 0.6 | 29.5 | 0.8 | 29.8 | 60.2 | 57.8 |
| XFs-0 | 572 | 0.3 | 15.5 | 0.4 | 13.2 | 29.0 | 50.8 |
| C3-17 | 665 | 88.8 | 120.0 | 5.4 | 73.4 | 198.7 | 298.8 |
| C3-41 | 663 | 23.7 | 42.3 | 2.1 | 22.0 | 66.5 | 100.2 |
| C3-7 | 664 | 118.8 | 367.6 | 2.3 | 24.6 | 394.5 | 594.2 |
| C3-71 | 662 | 28.4 | 57.5 | 2.5 | 25.8 | 85.8 | 129.6 |
| XC-17 | 817 | 33.3 | 28.1 | 2.5 | 29.8 | 60.4 | 73.9 |
| XC-41 | 810 | 46.8 | 52.7 | 3.0 | 47.7 | 103.4 | 127.7 |
| XC-7 | 819 | 49.7 | 84.2 | 9.2 | 81.1 | 174.4 | 213.0 |
| XC-71 | 825 | 32.8 | 28.7 | 2.3 | 28.7 | 59.8 | 72.4 |
| XCs-17 | 540 | 15.4 | 12.3 | 0.5 | 13.9 | 26.6 | 49.3 |
| XCs-41 | 535 | 17.8 | 17.8 | 0.9 | 16.6 | 35.3 | 65.9 |
| XCs-7 | 536 | 43.2 | 39.1 | 1.7 | 28.3 | 69.1 | 128.9 |
| XCs-71 | 535 | 63.1 | 66.2 | 0.9 | 18.2 | 85.3 | 159.5 |

The time target was missed. Only 11 of the 44 original SD runs were within 60 seconds per 1,000. For stored HC2, shape alone took 154.2 s, colour 3.8 s and the remaining work 28.1 s. The first held-out seed overlapped multiple competing CPU and memory intensive jobs. C3-7 shape took 367.6 s versus 34.8 s on development C3-29. A veto still pays for shape. It saves the rebuild only if drift also leaves the pass alone. No claim of a speed-up.

## Release verification

The production worker checked a separate copy of the stored HC1 pass without raw files. It moved 824 frames, set aside five and declined the subsequent drift correction. Comparing all 834 JSON frame records with the original SD result, only 796 changed. It is now discarded with its stored pose. The largest kept turn fell to 9.28°. The largest surface move remains 38.23 mm. The worker took 59.78 seconds, or 71.7 seconds per 1,000, over the target.

All five production Feature replays gave the dark-picture message. Every transform and discard flag was identical before and after the check.

| Replay | Stored | Worker seconds | Seconds per 1,000 |
|---|---:|---:|---:|
| F2 | 421 | 17.65 | 41.9 |
| F3 | 763 | 35.54 | 46.6 |
| F75 | 457 | 18.73 | 41.0 |
| XF | 1,041 | 29.18 | 28.0 |
| XFs | 572 | 14.02 | 24.5 |

- Release app suite with discovery skipped and 12 test threads gave 1,305 passed, 11 timeouts, 42 ignored and two filtered. Ten timeouts waited on simulated capture and one on alignment. All 11 passed on exact serial retry with unchanged time limits. The separate end-to-end integration test passed. There was no fully green parallel run.
- Both headless paths, the isolated reversal, the sparse turntable veto and the brightness test ran in the app suite. The production release build succeeded. No scanner or window test.
- The targeted release pipeline HH_PRINT rerun still fails at the original p95 assertion, 1.646 to 0.886 mm against a maximum of 0.823 mm. The later assertions in that test were not reached. No other pipeline tests were run in this round.

**Owner decision** — Keep the conservative turntable veto even where it gives up some improvement, until the shape check can verify the rotation independently? I recommend yes.
