# Hybrid HD live speed, 2026-12-22

## Result

The optimized serial stage met the 35 ms median and 45 ms p95 targets on all three Color recordings in a quieter window. It missed the target during competing work. The recorded worker, with colour tracking running, used 208 to 232 of the 240 C3 frames on a busy PC against 96 to 114 before this work; it did not reach camera cadence there. On a quiet PC it used 237 to 240 of 240 on all five Color recordings, against 169 to 195 before. Background fusion accumulated hundreds of jobs in full replay with the first version of this change; after the review it keeps up with the live rate of the measured passes (see Review). Nothing was measured on hardware.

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
| C3 repeat | 30.1 | 23.8 | 2.8 | 1.9 | 1.3 | 9.5 | 4.5 | 0.8 | 0.4 |
| XC repeat | 32.2 | 26.2 | 2.8 | 1.6 | 1.1 | 9.9 | 5.4 | 0.7 | 0.2 |
| C2 repeat | 31.1 | 24.8 | 2.6 | 2.0 | 1.3 | 9.8 | 4.4 | 1.1 | 0.5 |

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
| C3 repeat | 9.1 | 4.1 | 2.9 | 2.6 | 31.4 | 21.5 | 52.9 |
| XC repeat | 8.2 | 3.3 | 3.0 | 2.6 | 33.3 | 20.9 | 54.2 |
| C2 repeat | 7.4 | 3.9 | 1.4 | 2.5 | 32.4 | 20.1 | 52.4 |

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
| C3 repeat | 687 | 57.0 | 74.0 | 131.0 | 200 |
| XC repeat | 954 | 49.4 | 68.8 | 118.2 | 250 |
| C2 repeat | 451 | 65.0 | 67.8 | 132.8 | 0 |

Under contention the Color passes missed the 35 ms median or 45 ms p95 goal. C3's serial median was flat despite an eightfold increase in registration surfels. XC and C2 slowed late. Background load changed during the runs, so these two windows cannot isolate the effect of model size. Phase, median filtering and colour detection fell substantially. Coarse stereo and matching did not consistently improve. Alignment and storage are still serial. Changing search-tree tie behaviour or reducing samples would jeopardise the equivalence checks.

The quieter repeats reproduced every row and cloud of the reference. On C3, stereo averaged 30.1 ms instead of the loaded 58.7 ms. The repeated C3 and XC serial stages plus preparation took 52.9 and 54.2 ms respectively without overlap. Overlapping the two stages matters even with CPU headroom. The background workload changed across runs, so these results do not isolate the cost of fusion contention alone.

## Recorded worker

The first version of this section is withdrawn. Its test loaded only `camparam.yaml`, so the colour frames had no camera and the Color pass ran with its colour tracking off; the 230 and 240 of 240 frames it reported hold for tracking on geometry alone. The test now loads the colour calibration too and fails when a Color pass is measured without colour detection.

First 240 frames of C3 (Color, anchor off), 11.27 s, fed at their recorded times. Base is `9f7d087`, Pool is `a1833d6`, both with the corrected test; Review is this branch. Release builds with the repository's own profile (thin LTO), three rounds in turn at normal priority. Other programs kept the CPU at 43 to 97 % at the start of the runs.

| Run | Used of 240 | fps | Median ms | p95 ms | Stereo ms | Serial pipeline ms | Fusion ms per keyframe | Drain s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Base | 114, 114, 96 | 8.5-10.1 | | | 59-69 | 94-113 | 73-82 | 0.15-0.29 |
| Pool | 206, 206, 201 | 17.8-18.3 | 40.0-40.9 | 52.1-55.8 | 43-44 | 37 | 83-87 | 0.50-0.80 |
| Review | 208, 232, 228 | 18.5-20.6 | 31.4-40.3 | 44.3-52.1 | 40-43 | 30-37 | 37-38 | 0.11-0.15 |

The base's serial pipeline includes its stereo; its test did not print percentiles. Three earlier rounds ran at low priority while other work saturated the machine: Base used 48 to 103 frames, Pool 80 to 136, Review 73 to 132. The order Base, then the other two stays; Pool and Review are not separable there. The gain of Review over Pool in used frames is small and partly load; the shorter fusion job is the steady difference.

**On a quiet PC (0 to 13 % load before the start) the worker keeps up.** Same test, first 240 frames of all five Dec 20 Color recordings, two rounds in turn, same two builds (Base `9f7d087`, Review this branch):

| Recording | Base, frames used of 240 | Review, frames used of 240 | Review, median ms per frame (round 1) |
| --- | ---: | ---: | ---: |
| C3 | 192, 169 | 240, 240 | 16.0 |
| XC | 187, 177 | 240, 240 | 15.1 |
| C2 | 195, 186 | 240, 240 | 14.1 |
| C60 | 195, 188 | 240, 240 | 14.4 |
| XCs | 188, 185 | 240, 237 | 15.0 |

The numbers below are from the busy PC.

The serial stage of a Color pass with its colour tracking takes 30 to 37 ms of the 47 ms input interval, stereo another 40 to 43 ms on the pool. A clip of 11 s cannot show what a long pass does to the fusion queue (see Review). No live scanner test was performed. The offline worker omits transport, live decode and rendering.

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

## Review

Two reviews of the branch. What held was changed as follows. Each fix has a test that fails without it.

**Fusion fell behind for the whole pass (high).** Keyframes of C3 and XF were recorded and merged again on their own, then queued at the times the live pass delivers them:

| Pass | ms per keyframe before | after | Queue at Stop before | after | Drain after Stop before | after |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| C3, 823 keyframes, 7.5 M surfels | 259-314 | 46-50 | 398 | 1 | 146 s | 0.1 s |
| XF, 1206 keyframes, 6.8 M surfels | 267 | 29 | 694 | 1 | 222 s | under 0.1 s |

The runs did not share the same machine load, so the ratios are approximate. The queue columns are a simulation with measured job times, not a live pass. The surfels, their order and the counts are the same: the final hash was equal in every run, and 600 random sequences of merging, carving, clearing and changing the rules gave the same output bit for bit in the old and new code.

- Voxels are looked up in blocks of 4 x 4 x 4 with a cheap hash (`voxel_index.rs`), so the 27 voxels round a point cost at most eight lookups.
- Coarse support cells link their neighbours, and a refresh skips the cells in which nothing changed.
- The pose matrix is built once per keyframe instead of once per surfel.
- The seen-through test of carving runs on up to four threads of its own. It must not use the shared Rayon threads: they can be waiting for this very merge.

Nothing is thinned or dropped. The queue still has no limit: a computer that merges slower than the keyframes arrive still builds one up, and each waiting keyframe holds its own points. The status after Stop now says "Capture stopped · N points so far · finishing the surface…" until the last keyframe is merged. An ignored release test, `merging_a_keyframe_costs_less_than_plain_neighbour_lookups`, compares the merge with a yardstick on the same machine.

**The recorded worker measured a Color pass without colour tracking (medium).** Correct; see Recorded worker.

**Low findings, changed**

- A save during a long merge waited 30 s and then blamed the raw recording. It now waits for the merge, which it needs anyway, and applies the limit to the recording afterwards.
- A Hybrid or VCSEL frame with nothing in the depth window was matched twice, on the pool and again in the serial stage. The pool now hands on "nothing found".
- A panic while preparing a frame left the pass waiting for that frame for good. The frame now comes back unprepared.
- While paused, the pool kept matching frames nobody used. They now pass through unprepared.
- With three logical cores or fewer the stereo window was one frame and nothing overlapped. It is now at least two.
- The carving test covered little. A test now compares the surface with a plain implementation of the rules through merging, carving, clearing and wider cells.

**Not changed**

- Merging with stage 2 of the colour tracking (`agent/j-20261222-075711-450a`) conflicts in `point_to_plane.rs`, `replay.rs` and `scan-modes.md`. Take stage 2's `align_impl` with the profiling span at its start, and keep the profiling lines and the additional `None`.
- Three app tests with waits of 120 to 180 s can run out of time on a fully loaded PC. One of them (`a_colour_turntable_pass_records_...`) did so in one of the runs below; no product fault was found.
- A capture stopped within its first frames can lose its pass if the worker holds the tracker at that moment and no points have reached the interface. This follows from reading `finish_capture`, whose rule for empty passes this branch does not change. It may explain one failure of `a_continue_is_refused_with_a_reason_...` ("This pass is gone"), which did not come back in 230 runs of that test alone.
- Taking over a pass's surface while keyframes are waiting merges them on the interface thread if the worker does not hold the tracker at that moment. With the short queue this is brief; not measured.

**Checks.** `same.py` against the stage 1 references: all ten Dec 20 recordings with colour geometry off and the five Color recordings with anchor are identical, 15 of 15, 17,290 rows, same final clouds. Release tests with discovery excluded: SLAM 114 passed, Pipeline with its integration tests 146, app end to end 1. The app binary passed all 702 tests in two of its last three runs; the first of them ran into the time limit named above. Before that, `a_new_pass_is_a_fresh_scan_in_a_frame_of_its_own` failed once because it stopped the capture at the first point and then expected 1000; it now waits for those.
