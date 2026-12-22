# Hybrid HD live speed, 2026-12-22

## Result

The optimized serial stage met the 35 ms median and 45 ms p95 targets on all three Color recordings in a quieter window. It missed the target during competing work. The repeated offline worker kept all 240 inputs at camera cadence. Background fusion still accumulated hundreds of jobs in full replay, and the short worker check cannot establish sustained performance on hardware.

## Method

The reference is stage 1 at `7255748` with measurement hooks. Both builds use release optimisation, LTO off and 16 codegen units on a Ryzen AI 9 HX 370. The correctness replays use three Rayon threads per process. Timings use one replay at a time with the default Rayon pool. No camera, GUI rendering or USB transport is involved in offline measurements.

Hybrid depth runs inside the pipeline on the reference worker. The driver delivers decoded images. The worker starts its processing timer before calling the pipeline, so its original `proc_ms` **includes stereo**. A full replay also processes frames the live worker could have skipped. The recording, machine load, tracking settings and background fusion workload all affect the comparison with the older live numbers.

## Changes

- Prepare Hybrid and VCSEL stereo in the existing ordered pool. Return both depth and points. Keep turntable decisions, tracking and integration in order. At most two stereo jobs are outstanding by default, with the latest-frame channel upstream. Map capture and masking retain the direct path.
- Split independent phase pixels and median rows across Rayon workers. Keep each pixel's arithmetic order. Split FAST scoring and BRIEF description on large images, retaining the original keypoint ranking, tie breaks and descriptor order.
- Visit carving candidates in insertion order. Consecutive blocks of 256 surfels carry coarse cell bounds, so wholly included blocks need no index list and boundary blocks test the original cell keys. This avoids collecting and sorting the candidate list each frame.
- Preserve the original registration, visibility checks, sampling, keyframe policy, matching and solver. The loaded C3 profile put search-tree construction below 0.5 ms per input and back-projection near 2.2 ms. Neither justified changing the algorithm.

## Reading the timings

With `SCANCRAFT_PROFILE_PREPARED=1` the replay prepares each frame immediately before starting the serial timer. There is no overlap in that replay. The serial timing alone cannot predict throughput. The recorded worker test instead feeds the first 240 decoded C3 frames at their recorded timestamps to the latest-frame channel, runs previews, tracking and background fusion, and waits for fusion to drain. The UI receiver discards updates. Frames selected by this real-time test depend on scheduling, so correctness comparisons use the full ordered replays.

## Correctness

All 34 comparisons passed `same.py`, covering 32,220 rows. Every compared PLY was present. Poses, states, keyframes, the other deterministic CSV fields and final cloud bytes matched. The comparison omits clocks and the asynchronous running point count. This checks equivalence to the reference replay, independent of the quality of the original tracking.

| Recordings | Off | Anchor |
| --- | ---: | ---: |
| Dec 20 Color, C2 C3 C60 XC XCs | 5/5 | 5/5 |
| Dec 20 Feature, F2 F3 F75 XF XFs | 5/5 | 5/5 |
| Dec 15 turntable Color | 5/5 | 5/5 |
| Dec 15 handheld Color and Feature | 2/2 | 2/2 |

The Dec 20 references are the supplied gate and anchor results. Feature has no colour pose estimator, so its gate is shared. The Dec 15 references were regenerated from the original serial path in both modes. The full comparison used the prepared build at `65112e7`. The follow-up instrumentation adds timing spans and queue diagnostics, a worker test readout and benchmark support for the serial reference.

Release tests with discovery excluded passed in Hybrid (6), Color (16), Core (9), SLAM (110), Pipeline including integration tests (143) and the app binary (698). The new checks compare ordered cloud and depth data, phase and median results, colour feature ordering including ties, and carving visits against the sorted reference.

## Full passes

All four recordings use anchor, one pass at a time. The repeat rows show the same optimized code in a quieter window. Other builds and simulations on the machine competed for CPU during these runs. For the initial pairs CPU load at the start varied from 12% to 92% and changed within each pass. The changing load prevents a controlled speedup estimate. The first XF reference had a nine-minute gap in system activity during fusion drain and was repeated.

The median, p95 and first and last 100 medians are serial `proc_ms` in ms. Model sizes are registration surfel counts logged at the first profiled target construction and the last 200-call sample. Wall seconds include decoding, fusion drain and export. The pool rows measure ordered replay of prepared frames.

| Pass | Median | p95 | First | Last | Initial model | Late model | Wall s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| C3 base | 147.9 | 165.4 | 138.7 | 148.1 | 924 | 7546 | 335.97 |
| C3 pool | 38.3 | 53.6 | 39.9 | 38.4 | 924 | 7546 | 253.07 |
| XC base | 154.0 | 184.3 | 122.3 | 156.4 | 761 | 9914 | 391.59 |
| XC pool | 38.0 | 75.6 | 37.0 | 41.0 | 761 | 9914 | 323.80 |
| C2 base | 133.6 | 440.8 | 130.4 | 144.5 | 862 | 6320 | 267.79 |
| C2 pool | 33.5 | 80.9 | 35.2 | 45.2 | 862 | 6320 | 190.16 |
| XF base | 67.4 | 84.1 | 56.4 | 61.6 | 607 | 8202 | 226.64 |
| XF pool | 17.9 | 28.5 | 14.9 | 26.1 | 607 | 8202 | 286.28 |
| C3 repeat | 687 | 57.0 | 74.0 | 131.0 | 200 |
| XC repeat | 954 | 49.4 | 68.8 | 118.2 | 250 |
| C2 repeat | 451 | 65.0 | 67.8 | 132.8 | 0 |
| C3 repeat | 9.1 | 4.1 | 2.9 | 2.6 | 31.4 | 21.5 | 52.9 |
| XC repeat | 8.2 | 3.3 | 3.0 | 2.6 | 33.3 | 20.9 | 54.2 |
| C2 repeat | 7.4 | 3.9 | 1.4 | 2.5 | 32.4 | 20.1 | 52.4 |
| C3 repeat | 30.1 | 23.8 | 2.8 | 1.9 | 1.3 | 9.5 | 4.5 | 0.8 | 0.4 |
| XC repeat | 32.2 | 26.2 | 2.8 | 1.6 | 1.1 | 9.9 | 5.4 | 0.7 | 0.2 |
| C2 repeat | 31.1 | 24.8 | 2.6 | 2.0 | 1.3 | 9.8 | 4.4 | 1.1 | 0.5 |
| C3 repeat | 21.6 | 25.3 | 22.1 | 20.6 | 924 | 7546 | 93.86 |
| XC repeat | 20.8 | 24.8 | 17.6 | 21.4 | 761 | 9914 | 118.20 |
| C2 repeat | 19.6 | 24.4 | 18.6 | 21.3 | 862 | 6320 | 88.34 |

Mean ms per input frame. Stereo includes coarse matching, phase and median filtering. Pose contains detection, matching and solving.

| Pass | Stereo | Coarse | Phase | Median filter | Cloud | Pose | Detect | Match | Solve |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| C3 base | 91.3 | 42.9 | 27.9 | 18.1 | 2.5 | 29.2 | 20.2 | 1.3 | 0.5 |
| C3 pool | 58.7 | 48.4 | 4.5 | 3.2 | 2.3 | 16.8 | 7.7 | 2.1 | 0.5 |
| XC base | 87.8 | 40.6 | 29.3 | 15.6 | 2.2 | 39.6 | 31.3 | 0.9 | 0.2 |
| XC pool | 60.2 | 49.7 | 4.6 | 2.8 | 2.5 | 20.5 | 10.7 | 2.2 | 0.2 |
| C2 base | 109.6 | 56.3 | 30.1 | 19.1 | 2.6 | 33.5 | 20.9 | 4.6 | 0.5 |
| C2 pool | 61.3 | 50.1 | 4.7 | 3.4 | 2.8 | 19.5 | 8.4 | 3.1 | 0.6 |
| XF base | 55.3 | 28.7 | 15.9 | 9.2 | 1.2 | 0.0 | 0.0 | 0.0 | 0.0 |
| XF pool | 41.4 | 34.1 | 3.0 | 2.0 | 1.9 | 0.0 | 0.0 | 0.0 | 0.0 |

Registration includes alignment and keyframe storage. The base pipeline includes preparation. Prep + pipeline estimates the work before overlap, excluding asynchronous fusion.

| Pass | Register | Align | Store | After | Separate prep | Pipeline | Prep + pipeline |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| C3 base | 17.5 | 7.5 | 6.3 | 5.5 | 0.0 | 146.8 | 146.8 |
| C3 pool | 18.0 | 7.8 | 6.5 | 5.6 | 61.0 | 41.2 | 102.2 |
| XC base | 16.3 | 6.5 | 6.2 | 6.0 | 0.0 | 152.6 | 152.6 |
| XC pool | 18.1 | 7.4 | 6.9 | 6.2 | 62.7 | 45.5 | 108.2 |
| C2 base | 14.5 | 7.8 | 3.1 | 5.9 | 0.0 | 167.2 | 167.2 |
| C2 pool | 15.1 | 8.0 | 3.4 | 5.8 | 64.0 | 41.4 | 105.4 |
| XF base | 8.3 | 3.6 | 2.9 | 2.9 | 0.0 | 68.1 | 68.1 |
| XF pool | 13.5 | 5.3 | 5.3 | 4.6 | 43.3 | 18.6 | 61.9 |

Background fusion in ms per keyframe. Finish includes carving, visibility refresh and publishing. Outstanding includes the active job, sampled at 10 and multiples of 50. A zero lower bound means fewer than 10.

| Pass | Jobs | Insert | Finish | Total | Outstanding at least |
| --- | ---: | ---: | ---: | ---: | ---: |
| C3 base | 687 | 129.4 | 347.8 | 477.2 | 250 |
| C3 pool | 687 | 125.4 | 232.9 | 358.3 | 200 |
| XC base | 954 | 94.6 | 296.0 | 390.6 | 250 |
| XC pool | 954 | 105.0 | 215.5 | 320.6 | 250 |
| C2 base | 451 | 113.8 | 216.0 | 329.7 | 0 |
| C2 pool | 451 | 120.0 | 143.8 | 263.9 | 0 |
| XF base | 1103 | 52.1 | 149.0 | 201.0 | 450 |
| XF pool | 1103 | 92.1 | 163.5 | 255.6 | 450 |

Under contention the Color passes missed the 35 ms median or 45 ms p95 goal. C3's serial median was flat despite an eightfold increase in registration surfels. XC and C2 slowed late. Background load changed during the runs, so these two windows cannot isolate the effect of model size. Phase, median filtering and colour detection fell substantially. Coarse stereo and matching did not consistently improve. Alignment and storage are still serial. Changing search-tree tie behaviour or reducing samples would jeopardise the equivalence checks.

The quieter repeats reproduced every row and cloud of the reference. On C3, stereo averaged 30.1 ms instead of the loaded 58.7 ms. The repeated C3 and XC serial stages plus preparation took 52.9 and 54.2 ms respectively without overlap. Overlapping the two stages matters even with CPU headroom. The background workload changed across runs, so these results do not isolate the cost of fusion contention alone.

## Recorded worker

The worker test uses the default colour settings. Its 240 frames span 11.27 s. Rates divide processed rows by feed time and can include the last in-flight frames. Drain includes the worker finishing and flushing fusion. The different schedules select different subsets, so neither the job counts nor drain times are directly comparable at a fixed workload.

| Run | Start CPU % | Used | fps | Skipped % | Median ms | p95 ms | Stereo ms | Iteration ms | Jobs | Drain s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Base | 92.8 | 105 | 9.3 | 56.2 | 98.88 | 126.42 | 84.09 | 108.15 | 86 | 3.426 |
| Pool | 13.8 | 230 | 20.4 | 4.2 | 17.15 | 31.65 | 53.61 | 29.30 | 104 | 7.905 |
| Base repeat | 83.4 | 128 | 11.4 | 46.7 | 78.00 | 117.74 | 69.47 | 87.76 | 98 | 1.806 |
| Pool repeat | 83.8 | 240 | 21.3 | 0.0 | 11.27 | 20.48 | 44.10 | 21.89 | 105 | 2.759 |

The first pool run processed 230 frames, 20.4 fps with 4.2% skipped. Its 53.6 ms stereo latency exceeded the 47 ms input interval. Overlap helped, but at least 50 fusion jobs accumulated. In a separate stress run alongside correctness replays the pool processed 146 frames, with 25.1/43.8 ms serial median/p95 and 13.6 s drain. Serial timing alone can hide dropped frames. The unbounded fusion queue remains a memory and Stop-latency risk. The bounded preparation window does not bound that queue.

The worker repeat reached 240/240 frames. Starting CPU loads were close, but the competing workloads changed during the clips. The 2.76 s drain still matters at Stop. No live scanner test was performed. The older live C3 figure of 14.3 fps with 33% skipped is context only. The live worker has a different input schedule from full replay, and the offline worker omits transport, live decode and rendering. No claim of live parity follows from this short clip.

## Other modes

One loop of `serial_step_bench`, all-frame medians in ms. Preparation and serial medians are separate distributions. Surface hashes matched within every pair.

| Path | Frames | Base prep | Pool prep | Base serial | Pool serial |
| --- | ---: | ---: | ---: | ---: | ---: |
| Cross Lines Marker | 249 | 80.78 | 93.87 | 0.41 | 0.27 |
| Single Line Marker | 251 | 103.72 | 98.51 | 2.13 | 2.34 |
| VCSEL Feature | 36 | 0 | 35.73 | 48.67 | 3.98 |
| Hybrid handheld Feature | 1134 | 0 | 53.63 | 106.45 | 39.28 |

A second laser comparison reversed the order and started at 6–10% CPU load. Cross Lines prep measured 48.75 to 49.36 ms, serial 0.13 to 0.13 ms. Single Line prep measured 44.39 to 44.93 ms, serial 0.69 to 0.98 ms. The latter increase repeated. Mean normal estimation rose from 0.485 to 0.709 ms inside the unchanged laser crate, accounting for the difference in mean serial time. Registration stayed at 0.04 ms. This leaves a small measured Single Line slowdown unresolved. No changes were made to laser sampling or normal estimation. The handheld serial p99 also rose from 479 to 565 ms despite the lower median.

The XF pool replay finished later than the repeated reference even though its serial step was faster. Fusion averaged 256 vs 201 ms per keyframe with at least 450 outstanding in both runs. The timings come from different load windows. A faster serial stage will expose more of this backlog. The next performance investigation should separate the cost of insertion, carving and neighbourhood visibility updates on the same recorded keyframes.
