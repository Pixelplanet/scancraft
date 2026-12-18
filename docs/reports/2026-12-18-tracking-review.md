# POP 4 tracking review, 18 December 2026

**Recommendation.** Start by checking every return from tracking loss. The smallest first code experiment is to apply ICP’s normal check when scoring the final pose. Keep the existing safety gates. Then separate part motion from background for turntable work. In parallel, make the preview explain low signal and delayed processing. The most useful scanner retest is a return to a printed face after a brief occlusion.

- **Measured.** The three owner checks pass. Another handheld Color return at 450142 ms stores a keyframe despite a 233 px discrepancy on an independently matched patch. A good local fit is insufficient evidence of a globally correct pose.
- **Measured.** Every one of 356 sampled turntable image pairs contains stationary and moving tracks. Release reports zero lost frames yet estimates little rotation.
- **Measured.** The two apparent three-second Feature freezes contain 140 packets, all filtered for low fringe modulation. Shorter LED gaps follow slow processing. One queue change cannot address both.
- **Scope.** Assessment only. No scanner or application behaviour changed. Ranked choices and owner tests follow the evidence.

## Scope and reproducibility

**Measured** refers to local release runs or counts from the supplied data. **Code** denotes source inspection at `da421f5`. **Prior** denotes existing project evidence or owner observations. **Hypothesis** covers causes that cannot be isolated here, expected gains and all proposed work. No device, GUI, discovery, network capture or live timing experiment. No tracking changes in this review.

T1–T5 are the five first-round turntable Color scans in recording order, H the handheld Color and F the handheld Feature (all pre-LED change, build `1f646fa`). L1–L3 are handheld Color after the LED and window change (`dd0e063`). X, S and V are the USB public set, respectively Cross Lines Marker, Single Line Marker and VCSEL Feature. The three Revo previews are comparisons only. The alignment project and shell/scraper sets are for general proposals, outside the Hybrid tracking baseline.

**Measured, baseline recipe.** Run in an isolated worktree with an external target, temporary and output directory. Build once and invoke the resulting unit test executable once per pass (the ignored wrapper calls `replay_pass_cli` in logged mode). Equivalent commands below use placeholders. No wall-clock pacing or queue simulation. Same device timestamps and recorded RGB picks where available. Changing the build can change the trajectory. Replaying a recording cannot turn on a lamp or retry a USB command.

```powershell
$env:CARGO_INCREMENTAL = '0'
cargo test --release -p scancraft --bin scancraft --no-run
$env:SCANCRAFT_REPLAY_PROJECT = $project
$env:SCANCRAFT_REPLAY_ID = $passId
$env:SCANCRAFT_REPLAY_OUT = $externalOutput
& $testExe replay_local_recording --ignored --nocapture --skip discovery
$env:SCANCRAFT_TRACKING_PASS = $ledPass3
$env:SCANCRAFT_TRACKING_EXPECT = Join-Path $ledPass3 'tracking-expect.txt'
& $testExe recorded_tracking_respects_registration_gates --ignored --nocapture --skip discovery
```

Set the expectation override explicitly. [The test](../../apps/scancraft/src/replay.rs#L1455) looks for an underscore by default. The supplied filename has a hyphen. A green test without that override could check zero owner judgments.

## Release baseline

**Measured.** Rows per replay second use the CLI elapsed time including decoding and final fusion, before PLY export. One run per pass on this PC, rounded to the CLI's 0.1 s precision. Treat as indicative (disk cache and other work, including packet analysis during early runs). Compare future builds in alternating order over at least three repeats. T, S, L denote tracking, slow and lost. R is the relocalized flag, counted within states, not extra frames. Other covers nontracking rows. Points are the final fused count, independent of asynchronous per-row totals.

| Pass | Rows | s | fps | T / S / L | R | Other | Keyframes | Points |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| T1 | 914 | 72.6 | 12.59 | 914 / 0 / 0 | 0 | 0 | 183 | 141897 |
| T2 | 413 | 34.6 | 11.94 | 413 / 0 / 0 | 0 | 0 | 77 | 112383 |
| T3 | 624 | 46.8 | 13.33 | 624 / 0 / 0 | 0 | 0 | 19 | 26994 |
| T4 | 451 | 37.2 | 12.12 | 451 / 0 / 0 | 0 | 0 | 8 | 35202 |
| T5 | 673 | 55.7 | 12.08 | 673 / 0 / 0 | 0 | 0 | 39 | 89309 |
| H | 391 | 41.9 | 9.33 | 379 / 1 / 11 | 2 | 0 | 254 | 413643 |
| F | 701 | 63.6 | 11.02 | 643 / 1 / 57 | 2 | 0 | 460 | 709496 |
| L1 | 2170 | 164.3 | 13.21 | 2170 / 0 / 0 | 0 | 0 | 12 | 55599 |
| L2 | 163 | 45.8 | 3.56 | 106 / 2 / 45 | 1 | 10 no geometry | 92 | 195481 |
| L3 | 327 | 31.6 | 10.35 | 211 / 10 / 106 | 1 | 0 | 182 | 373447 |
| X | 120 | 4.5 | 26.67 | 119 / 0 / 0 | 0 | 1 idle | 119 | 8062 |
| S | 117 | 4.1 | 28.54 | 116 / 0 / 0 | 0 | 1 idle | 116 | 2044 |
| V | 20 | 0.6 | 33.33 | 20 / 0 / 0 | 0 | 0 | 1 | 3110 |

**Measured.** All 13 wrappers passed. L3 is the only supplied expectation case. Its separate audit passed **3/3**, 221 accepted, 106 refused and 182 fused frames. 1070214 and 1070308 were lost with zero inliers and no fusion. 1076248 was tracking with 2,410 inliers, 0.400 mm RMSE and keyframe 110. Its role changed from a tentative live re-lock to ordinary tracking. Release loses 106 frames versus 57 live. Reducing bad fusion takes priority, but the additional losses need investigation. F likewise goes from 24 to 57 lost. H improves from 56 to 11 by count alone. These are cross-build comparisons, not single-variable gate experiments.

## Does a re-lock put the surface back in the right place?

**Measured.** Group consecutive lost rows in each replay CSV. [Relocalization](../../crates/scancraft-slam/src/lib.rs#L1756) proposes a tentative pose, still lost with no fusion. Count a confirmation when the next row is tracking or slow. A direct recovery follows a lost row without that flag. All times below are device ms.

| Pass | Lost runs | Tentative → confirmed | Where to inspect |
|---|---:|---:|---|
| H | 7 | 2 → 1 | 449718 fails confirmation. 450048 → 450142 ends a five-frame loss. Keyframe 141 has 954 inliers and 0.542 mm RMSE. |
| F | 6 | 2 → 1 | 29 lost at 534173–536530, including failed 534173. 536624 confirms with 3125 inliers. Another 13 lost at 548928–550908. Last 12 stay lost. |
| L2 | 4 | 1 → 1 | 40 lost at 747680–754233. 754280 confirms with 1702 inliers, 0.350 mm. Three lost before the dark tail. |
| L3 | 10 | 1 → 1 | 28 lost at 1065170–1066678. 1066772 confirms with 493 inliers, 0.407 mm. 56 lost at 1069695–1074786, then a direct return. 12 more at 1078180–1078793. |

**Measured drift between builds.** Join by device time and keep only rows accepted by both. Median / maximum translation differences in mm are H 0.48 / 459.32 (324 pairs), F 2.48 / 48.56 (644), L2 0 / 36.53 (108) and L3 21.49 / 119.91 (213). H first exceeds 10 mm at 450142. L3 first exceeds 1 mm at 1066772 and 100 mm at 1069223. These locate divergence, not which build was correct.

Zero logged inliers account for 5/11 H, 14/57 F, 26/45 L2 and 69/106 L3 losses. This includes early exits. A failed row can also report the best rejected fit. F returns at 548928 with conflict 0.0817, above the 0.08 recovery limit. [Support](../../crates/scancraft-slam/src/lib.rs#L928) initially requires 35% of recent median support after eight samples plus an absolute floor, with a lower relative requirement after prolonged loss. Geometry can fit one wall under several translations. No single CSV field establishes the reason for every rejection.

### Independent image check

**Measured, diagnostic only.** Compare the last accepted RGB before each lost run to the first accepted return. For each confirmed return also compare that frame to five processed rows later. Controls use adjacent rows ending at zero-based indices 10, 34 and 58 per pass. Use the logged RGB timestamps, not fresh nearest-time pairing. In all ten Hybrid logs every numeric RGB timestamp differs from depth by ≤4 ms. This checks timestamps, not synchrony of exposure.

Reproduction with Python/OpenCV and SciPy on the private data follows. It uses a different feature extractor from tracking and no fitted depth, although the images themselves are shared.

1. For each RGB chunk decode bytes 8 through the final four bytes (excluded) as greyscale JPEG. The trailing little-endian u32 is color_ms. Run `SIFT_create(nfeatures=2000)`, L2 two-neighbour matching both ways, mutual best and 0.75 ratio both ways. With RNG seed 123 use `findHomography(x,y,RANSAC,3.0)` to isolate a coherent image patch. Require ≥30 inliers for comparisons. This favours planes and cannot identify the part.
2. Use [recorded colour calibration](../../crates/scancraft-driver-revopoint/src/calibration.rs#L332), `undistortPoints`, and the world-from-scanner XYZW quaternion and translation in each row. Transform world to camera by inverse pose, (x,−z,y), then calibrated RGB rotation and translation.
3. For each first ray (x,y,1), sweep RGB optical depths 150–700 mm in 2 mm steps. Transform through world to the second camera. Among positive-depth candidates take the minimum Euclidean pixel residual after distorted projection. Separately measure the nearest distance in mm to the other ray, allowing its best depth in the same interval. Report medians. These permissive minima test consistency, not absolute surface errors. Approximation, blur, repeated print, occlusion and independent motion can all affect them.

| Pass and interval | Patch matches | Median px release / original live | Release ray gap mm | What was stored |
|---|---:|---:|---:|---|
| H 449624–450142 | 173 | 232.77 / 16.73 | 102.32 | Keyframe 141, 2583 new points logged |
| F 531062–536624 | only 6 mutual | — | — | Keyframe 245, 4503 new points logged |
| F 536624–536954 | 118 | 97.40 / 104.99 | 11.63 | Keyframes 245–248 |
| L2 747539–754280 | 62 | 15.47 / 4.23 | 2.51 | Keyframe 69, 3974 new points logged |
| L3 1065076–1066772 | 59 | 6.75 / 26.49 | 0.83 | Keyframe 69, 342 new points logged |
| L3 1069601–1074833, direct | 84 | 18.13 / 507.74 | 2.97 | Keyframe 104, 14507 new points logged |

**Measured.** At an exploratory 4 px median threshold, 0/12 controls exceed it (median 0.385 px), 3/3 assessable confirmed returns do, as do 4/4 subsequent five-row windows and 9/18 assessable direct returns out of 21. The five-row medians are 26.25, 97.40, 6.88 and 4.73 px respectively. Intervals differ in motion and duration. This is a review queue, not a population error rate. The L3 return at 1078840 has only 14 coherent matches and needs manual inspection.

**Hypothesis.** H is the strongest wrong-placement candidate. The accepted translation changes 154 mm in 518 ms. Even before homography filtering all 214 mutual matches miss by over 4 px. Using 449529 or 449435 instead as anchor still gives 284 or 323 px (124 or 115 coherent matches). Three keyframes in the next six accepted rows report 6,716 new points in total despite continued image disagreement. A locally good plane fit can thus carry substantial surface into a suspect coordinate frame. F also shows severe disagreement after recovery, on both builds. A later view can overwrite or merge points, so these counts do not measure permanent damage. There is no independent pose or surveyed outer surface here. A millimetre claim about the final part requires the reference test below.

## Live throughput and gaps

**Measured** from each original `capture.json` session's frames and `tracking.csv`. Active fps = processed × 1000 / final host_ms, ending at the last processed frame. Counters are received / skipped for newer / device_unsent. Keep the driver's unsent counter separate from worker skips. All ten have zero packet_replaced. p50/p90 use linear percentiles of proc_ms. [Worker timing](../../apps/scancraft/src/worker.rs#L1021) ends before display colourisation. [color_ms](../../crates/scancraft-io/src/capture.rs#L411) records pairing time, **not duration**. The previously quoted 72–82 ms medians are consistent with total processing, so assigning them to colour alone would misdirect optimisation.

| Pass | Active fps | Received / skipped / unsent | Process ms | Live T / S / L / R | Live points |
|---|---:|---:|---:|---:|---:|
| T1 | 18.42 | 1056 / 142 / 19 | 51.6 / 61.5 | 402 / 0 / 510 / 0 | 2551 |
| T2 | 18.45 | 479 / 66 / 19 | 51.5 / 59.8 | 411 / 0 / 0 / 0 | 13283 |
| T3 | 19.06 | 699 / 75 / 20 | 52.0 / 55.1 | 350 / 96 / 0 / 0 | 7445 |
| T4 | 17.89 | 539 / 88 / 27 | 53.6 / 61.9 | 242 / 207 / 0 / 0 | 2582 |
| T5 | 17.25 | 831 / 158 / 27 | 57.0 / 61.6 | 370 / 84 / 0 / 0 | 2160 |
| H | 10.61 | 746 / 355 / 67 | 81.7 / 104.8 | 333 / 2 / 56 / 3 | 398746 |
| F | 13.74 | 875 / 174 / 76 | 55.3 / 69.7 | 674 / 3 / 24 / 2 | 755067 |
| L1 | 15.49 | 2976 / 806 / 61 | 61.0 / 65.8 | 2170 / 0 / 0 / 0 | 55626 |
| L2 | 9.52 | 280 / 117 / 133 | 73.6 / 97.9 | 112 / 3 / 38 / 5 | 184918 |
| L3 | 12.46 | 542 / 215 / 80 | 72.1 / 89.6 | 269 / 1 / 57 / 3 | 340775 |

### Two causes of an apparently frozen feed

**Measured.** I decoded the recorded USB packets independently of the tracking CSV, before the [driver's frame filter](../../crates/scancraft-driver-revopoint/src/streams/hybrid.rs#L177). F has 1,136 records and L2 has 5,827. Both have a 47 ms median interval (48 ms p90). The roughly 21 Hz input leaves 47 ms for sustained serial processing. Every live Hybrid median exceeds that. Even perfect queueing cannot keep every frame at those costs.

Reproduction with Python, NumPy and zstandard on these two chunked recordings (`python gaps.py <raw.bin>`). The USB layout follows [media.rs](../../crates/scancraft-driver-revopoint/src/media.rs#L424). Read the in-band counter before zeroing the header. Each printed row is device ms and left fringe modulation. Count strictly between the endpoints below.

```python
import struct, sys, numpy as np, zstandard
z = zstandard.ZstdDecompressor()
with open(sys.argv[1], "rb") as f:
    f.read(8)
    while header := f.read(10):
        codec, size, raw = struct.unpack("<HII", header)
        data = f.read(size)
        packet = z.decompress(data) if codec else data
        assert len(packet) == raw and packet[17:21] == b"abcd"
        t = struct.unpack_from("<I", packet, 37)[0]
        q = np.frombuffer(packet, "u1", offset=17).reshape(10, -1)[:4, ::49].astype(float)
        q[0, :3] = 0  # samples at 0, 49 and 98 in the 128-byte header
        print(t, abs(q[:2] - q[2:]).mean())
```

| Pass and device ms | Intervening packets | Below 3 | Median modulation | Evidence |
|---|---:|---:|---:|---|
| F 531062–534173 | 65 | 65 | 2.6 | Host gap 3076 ms, preceding work 54.9 ms |
| F 545345–548928 | 75 | 75 | 2.5 | Host gap 3568 ms, preceding work 47.4 ms |
| F 560807–562646 | 38 | 0 | 4.1 | Host gap 113 ms after 1893 ms work at 560618 |
| L2 749660–750980 | 27 | 0 | 7.9 | Host gap 91 ms after 1445.5 ms work at 749472 |
| L2 751263–752677 | 29 | 0 | 7.3 | Host gap 86 ms after 1514.6 ms work at 751074 |
| L2 after 758334 through 1011853 | 5378 | 5378 | 0.5 | No more tracking rows for 253.5 s |

Maximum internal packet interval in each interval is 48 ms. **Code** drops the entire frame on mean modulation below 3 even after startup. F crosses this threshold despite continuing delivery and returns lost both times. L2's last ten no-geometry rows and long dark tail explain why its 272.4 s session has only 17.116 s on the active clock (0.60 fps over the full session). **Hypotheses** include pointing away, a small illuminated area or illumination loss. The data do not establish which. The shorter L2 gaps follow long computations on lost frames. The consumer sees a backlog, then advances to a newer timestamp. Those gaps are poor evidence of a USB freeze. The historical [one-frame Hybrid hang](../protocol/hybrid.md#solved-2026-11-10-display-type-before-output-format) had a different signature.

### What consumes the frame budget

**Measured, diagnostic build.** After all stock runs I repeated five passes with temporary local counters. Reproduce by enabling [prof](../../crates/scancraft-core/src/prof.rs) around the same ignored replay test, adding spans around `hybrid_depth` in [HybridStereoDepth](../../crates/scancraft-pipeline/src/hybrid.rs), and around `observe`, the match loop and `solve` in [ColorTracker](../../crates/scancraft-color/src/tracker.rs#L157). Divide total ms per span by processed rows, including missing estimates as zero. Subtract the timed extra nearest-neighbour audit from registration. Treat sub-ms differences as noise. Nested timings overlap. Fusion runs on a separate thread. No live UI, preview range stereo, real-time scheduling or USB wait is profiled here.

| Pass | Geometry incl. stereo | Hybrid depth alone | Pose estimator | Observe / match / solve | Registration | Async fusion |
|---|---:|---:|---:|---:|---:|---:|
| T2 | 35.3 | 34.3 | 14.2 | 13.3 / 0.7 / 0.2 | 6.4 | 2.5 |
| H | 38.3 | 36.6 | 18.7 | 17.0 / 1.2 / 0.4 | 10.3 | 19.2 |
| F | 36.5 | 35.1 | 0 | — | 27.1 | 19.6 |
| L2 | 42.3 | 40.4 | 11.1 | 9.9 / 0.9 / 0.3 | 43.1 | 15.8 |
| L3 | 40.9 | 39.2 | 11.8 | 10.1 / 1.3 / 0.4 | 18.2 | 17.5 |

All five diagnostic CSVs match baseline except host_ms and proc_ms, and all final point counts match. Observe includes greyscale conversion, downsampling, detection, description and depth registration. L2's large registration mean includes recovery work. Its whole replay also reads the long low-signal tail.

**Code.** [Hybrid](../../crates/scancraft-hybrid/src/lib.rs) uses fast coarse stereo plus phase refinement. The [driver](../../crates/scancraft-driver-revopoint/src/device.rs#L951) can drop the newest frame on a full four-slot channel, while the [direct worker](../../apps/scancraft/src/worker.rs#L453) drains to the latest survivor. That policy can still deliver stale data after a long computation. Host stereo does not have a frame-pool preparer here. The live worker may also run a separate [range preview](../../apps/scancraft/src/worker.rs#L727). While lost, [registration](../../crates/scancraft-slam/src/lib.rs#L1688) normally retries keyframe search every third frame. Without IMU the default search tries up to four separated views based on order and centroid, without appearance retrieval.

**Hypothesis.** On H a 2× Hybrid kernel would save about 18 ms before transfer costs. Eliminating the entire match and PnP solve would save only about 1.6 ms. Even halving stereo alone leaves little margin to sustain 21 Hz. Optimise depth and the observation step, then remeasure end to end. A GPU fusion backend alone would leave the main serial stages intact.

### How often the PDF's score issues matter

**Measured.** Carry query indices alongside the unchanged correspondence list. Count distinct indices inside the final PnP reprojection gate for each estimate meeting the current fixed rule. Separately rescore the accepted transform against the same registration target at the finest distance gate, counting pairs with transformed normal dot below 0.5. Compare remaining support to that row's actual floor. This is a fixed-trajectory diagnostic. A different fit can change later decisions.

| Pass | Fixed estimates | Under 100 unique | Normal mismatch share | Accepted fits below floor after exclusion |
|---|---:|---:|---:|---:|
| T2 | 4 | 4 | 0.79% | 0 / 412 |
| H | 107 | 94 | 1.96% | 2 / 379 |
| F | — | — | 2.80% | 2 / 643 |
| L2 | 28 | 24 | 1.84% | 0 / 107 |
| L3 | 101 | 72 | 2.83% | 2 / 220 |

H is the most actionable example. At 449624, 963 minus 37 leaves 926 against a floor of 949. At 450142, 954 minus 35 leaves 919 against 937. Neither row had a colour hint. These two borderline fits flank the strongest image discrepancy. Conversely F's confirmation still has 3034 against 623, so normal scoring alone cannot ensure safety. Do not equate duplicated colour support with the cause of H's jump. Test the scoring change in isolation before retuning thresholds.

**Measured local surface check.** For each confirmed return, compare registration surfels from stored keyframes among the first six rows starting at confirmation against the last twelve stored keyframes before the lost run. In world coordinates take nearest neighbours within 4 mm and normal dot >0.5. Report overlap and median / p95 absolute point-to-plane separation in mm. This samples geometry supplied to fusion, not a held-out truth surface.

| Return | Overlap | Median / p95 mm |
|---|---:|---:|
| H 450142 | 69.7% | 0.32 / 1.04 |
| F 536624 | 57.7% | 0.24 / 0.88 |
| L2 754280 | 69.6% | 0.18 / 1.12 |
| L3 1066772 | 83.5% | 0.16 / 0.78 |

For comparison, direct returns F 551096, L3 1074833 and L3 1078840 give 65.9%, 45.7% and 19.9% overlap with p95 separation 2.94, 0.48 and 2.04 mm. At 1078840 the normal check would also leave 285 matches against 292 required. H shows the danger of judging by a small normal residual alone. Nearby points can belong to very different parts of a flat printed face.

### Turntable motion and the Revo comparison

**Measured.** The five T passes all report tracking throughout on release. Here is a separate test of whether a stationary scene can explain the images. On every tenth recorded RGB JPEG starting at zero, compare successive samples with OpenCV `goodFeaturesToTrack(gray,800,0.01,8)` and default pyramidal Lucas–Kanade flow in both directions. Keep successful round trips under 1 px. Take the median displacement per region per pair, then its median across pairs. Centre means the central half of each dimension, border the outside 10% along any edge. Mixed pairs have at least 15 tracks under 1 px and at least 15 moving ≥5 px anywhere. Pose excursion is max 2 acos(|qw|) from identity in the replay CSV. Spans are unsegmented 1st–99th percentile XYZ projections on descending covariance axes, rounded to mm, from the final PLY.

| Pass | Centre / border px | Mixed pairs | Excursion | Cloud spans |
|---|---:|---:|---:|---:|
| T1 | 7.12 / 0.04 | 105/105 | 13.9° | 316 × 148 × 92 |
| T2 | 8.40 / 0.04 | 47/47 | 9.7° | 286 × 117 × 70 |
| T3 | 4.48 / 0.04 | 69/69 | 2.4° | 326 × 103 × 56 |
| T4 | 4.51 / 0.04 | 53/53 | 1.6° | 308 × 139 × 78 |
| T5 | 5.21 / 0.03 | 82/82 | 5.3° | 308 × 135 × 100 |
| H | 54.54 / 23.92 | 46/78 | 83.0° | 412 × 356 × 228 |
| F | 101.13 / 15.43 | 69/108 | 86.6° | 595 × 372 × 163 |

L1 is effectively a stationary control for most of its duration (0.01 / 0.02 px, 0/299 mixed). **Hypothesis.** In T the tracker often follows the stationary scene while the middle moves. H and F illustrate why a foreground classifier based on pixel speed alone would be unsafe. Perspective, moving hands and highlights can also produce mixed motion. No encoder or part labels establish true rotation. No turntable Feature pass exists.

**Code and prior.** [Turntable filtering](../../crates/scancraft-pipeline/src/turntable.rs) can fall back to uncropped depth. [Color](../../crates/scancraft-pipeline/src/color.rs#L127) masks feature depth when a volume exists and gates weak turntable priors. Without reliable support, the background can still win both feature consensus and geometry. Preserving depth is the right fallback for coverage. [Earlier range study](2026-12-15-hybrid-color.md) puts the box across the old near limit. Do not equate release gains on the old recordings with a live test of the new window.

**Measured.** Same PLY calculation on Revo's three preview files gives 3,053 (260 × 123 × 106), 41,169 (400 × 290 × 106) and 147,182 (637 × 374 × 131). No common trajectory, voxel pitch, segmentation or truth. This shows wide variation even on the same box. Neither the largest cloud nor the thinnest one establishes the best outer face. Revo's responsiveness and residual misalignment are owner observations. Its previews provide no comparable frame counters.

### Start, stop and command differences

**Measured.** Pair capture-click and capture-running timestamps in the two application logs in order. Ten starts span 13.400–19.380 s (three LED starts 15.897–15.996 s). Twenty driver stop-to-stopped intervals including previews span 1.722–1.868 s. Across 22 SET summaries, selector 1 takes 3.031–4.378 s with 30–43 refusals before success. L3 had the preview stopped at +1.745 s, depth first frame +10.200 s, colour open +14.796 s and running +15.902 s. The preview start can precede the click. Counting two complete reloads after every click would overstate that cost. [USB SET](../../crates/scancraft-driver-revopoint/src/usb/windows.rs#L480) retries the bad-length result every 100 ms within a deadline. The error by itself does not prove a malformed payload.

**Measured and code.** Filter the redacted SDK command log for hexadecimal register tokens in order. Lines 75–164 show 200–600 mm, 3000 µs exposure written twice, 6000 at 0xb11, projector then white fill. Lines 222–296 include the repeated exposure, fill and 0x481 trigger. Lines 345–405 show 11000, repeated exposure, fill off, trigger and projector enable. No 0x903 in that log. [Hybrid setup](../../crates/scancraft-driver-revopoint/src/streams/hybrid.rs#L88) already uses the Revo-style USB Color sequence with an extra General gain write, plus [RGB startup](../../crates/scancraft-driver-revopoint/src/device.rs#L640). Default USB Feature uses 11000 with a single exposure write and gain. Its optional `SCANCRAFT_USB_HYBRID_REVO=1` repeats exposure and brightness and omits General gain. It does not duplicate every trigger in the log. Device commands cannot be evaluated by replay.

## Cross-check of the supplied engineering audit

**Code inspection**, not a claim that every reachable defect occurred here. The PDF's page 1 excludes the SLAM entry point, pipeline and app. Pages 2–9 are useful leads. The hardware roadmap on pages 10–14 is outside this assessment. The reusable idea is to calibrate time, units and extrinsics and verify any external pose as a prior. There is no evidence here for changing POP 4 tolerances to RGB-D presets.

| PDF topic | Result against the full release | Proposed disposition and check |
|---|---|---|
| Duplicate colour votes, pp. 2, 5–6 | Confirmed. [Matching](../../crates/scancraft-color/src/features.rs#L210) is mutual within a pair. [estimate](../../crates/scancraft-color/src/tracker.rs#L172) appends each pair across up to three references and counts correspondences through PnP. A 100-hit threshold can theoretically be met by 34 query indices. | Rank 1 below. Keep corroborating references but count unique, spatially distributed evidence. Test triplicated views. |
| Fixed bypass, p. 7 | Incomplete. [ColorPoseEstimator](../../crates/scancraft-pipeline/src/color.rs#L139) uses 100 and 1.8 px. [Tracker](../../crates/scancraft-slam/src/lib.rs#L1598) scores that pose with zero optimisation iterations, applies geometric gates and can fall back to ICP. A sufficiently dominant colour-only fit can still qualify. | Preserve tangential motion on printed planes while testing for contradicting observations. Do not blindly refine every fixed pose. |
| ICP score and damping, pp. 2–3, 8 | Confirmed asymmetry in [align](../../crates/scancraft-slam/src/point_to_plane.rs#L85). Iterations require transformed normal dot ≥0.5. Final distance scoring omits it, including on zero-iteration fits. The trace term mixes rotation and translation scales. Severity is scene dependent. | Test scoring independently of centred, scaled damping. Compare identical planes, boxes and opposite thin faces translated by 0, 300 and 3000 mm. Check pose invariance and weak directions. A singular view must still fail safely. |
| Restart state, pp. 2, 6 | [estimate](../../crates/scancraft-color/src/tracker.rs#L187) clears failures on a proposal, reject only clears pending, reset leaves counters and stats. The existing five-failure restart handles missing estimates with accepted geometry. The suggested simple increment in reject would still reset on each proposal. | Separate proposal failure from consecutive downstream rejection. Test repeated rejected estimates, missing camera and reset. Only rebuild anchors on a trusted pose. |
| Features and RGB, pp. 5–7 | Single-scale luma, rounded BRIEF, global truncation, splat-2 edge ambiguity, finite-difference PnP and the unused XYZ buffer on the depth-only lookup path are credible targets. Grid example uses full resolution. At 1280 × 1024, detection actually sees 640 × 512, 320 cells and quota 4. [Selector](../../crates/scancraft-color/src/keyframe.rs#L149) can encode every raw candidate and retains level on reset. Sharpness gates early first selection, no absolute later floor. Existing JPEGs are shared. | Test an all-blurred window and reset, occlusion boundaries and raw/JPEG allocations. Separate texture selection from pose tracking. No evidence that JPEG encoding dominates these passes. |
| Cleaning hazards, pp. 2–5 | [filled_silhouette](../../crates/scancraft-fusion/src/segment.rs#L1015) floods a potentially enormous rectangle. [VoxelFilter](../../crates/scancraft-fusion/src/voxel.rs#L43) uses last colour and mean normals. [Outlier](../../crates/scancraft-fusion/src/outlier.rs#L51) skips by squared distance and ignores insertion errors. Plane gating uses normal magnitude. | General rank 1. Preserve uncertainty when opposite normals cancel. Compare the existing plane fit against centred f64 principal axes on translated and nearly collinear inputs before replacing it. Avoid broadening table removal without part-retention tests. |
| Invalid pixels, pp. 3, 6–9 | NaN can evade bounds or round to integer zero in [registration](../../crates/scancraft-color/src/registration.rs#L60), image sampling and [carving](../../crates/scancraft-slam/src/carve.rs#L120). | Reject nonfinite or invalid projection inputs before indexing. Test NaN on each axis, invalid scale, tiny images and truncated buffers. No observed link to these losses. |
| Fusion and thin walls, pp. 8–9 | [Fusion](../../crates/scancraft-slam/src/fusion.rs#L103) uses an unbounded channel. [Surface](../../crates/scancraft-slam/src/surface.rs#L314) can merge by distance or same cell before normal compatibility, then flips opposite normals. Distinct from live input drops. | Measure pending bytes, drain time and peak memory with an artificially slow consumer. Apply backpressure before accepting more work, never silently drop stored keyframes. Test sub-voxel double walls, normal flips and rebuild determinism. |
| Legacy ICP, CI and refactors, pp. 8–9 | The active loop calls point-to-plane. Missing dedicated test directories does not imply missing tests (inline colour/SLAM tests plus [pipeline gates](../../crates/scancraft-pipeline/tests/tracking_gates.rs)). | Defer legacy solver tuning, blanket hashing changes and file splits as performance fixes pending call counts and profiles. |

## Tracking proposals in priority order

**Hypotheses.** Costs are rough engineering effort including focused tests, excluding owner capture time. Small = 1–3 days, medium = roughly a week, large = several weeks. Risks refer to accepting wrong geometry or losing valid surface unless noted. Test each change separately against the baseline. A speed win cannot buy an extra wrong fusion.

| Rank | Change and expected gain | Cost / risk | Deciding experiment |
|---|---|---|---|
| 1 | **Verify recovery against the last trusted view.** Include direct returns after loss. Hold uncertain keyframes outside the model until a distinct view verifies them. Compare tracked image patches or depth landmarks against the pre-loss anchor, check spatial spread and competing rigid fits, and detect underconstrained sliding. In Color, count one vote per query and downweight inconsistent depth edges. In Feature use observed geometry, optionally RGB as a veto only when available. Expected gain is avoiding another H-sized displacement. | Medium–large / high risk of prolonged loss on blank parts. Missing evidence should trigger guidance, never fabricated motion. | Log decisions first without changing acceptance. Duplicate reference views must not promote a weak estimate. Review H 450142, F 536624–536954, L2 754280 and L3 1074833 frame by frame. Retain all three owner judgments. On known poses require zero misplaced fused frames. Measure recovery delay and coverage separately. |
| 2 | **Make ICP support consistent.** Compare normal-compatible final scores to existing ones for every path including fixed fits. Log support before and after the check. Estimate weak directions on a centred, scaled system before trying different damping. Expected gain is fewer wrong-face and tangential successes. | Small for scores, medium for conditioning / medium risk at grazing angles and noisy normals. | First use opposite-face and shifted-origin tests from the audit. Then repeat every replay and [simulated gate test](../../crates/scancraft-pipeline/tests/tracking_gates.rs). Reject any variant that merely trades one slide for a confident slide elsewhere. |
| 3 | **Separate motion for registration from the data kept for fusion.** Fit a stationary/background and a moving/part model from depth-supported tracks, use a soft user seed or persistent region to select the part, and check geometry on the same group. Feature needs 3D clusters and motion consistency. If equally plausible, hold the frame. Retain raw depth for later reprocessing, including ambiguous edges. | Large / high. Slow rotation and camera motion can exchange the groups. | T1–T5 plus new marked-angle Feature and Color runs. Score angle error, false background locks, surface completeness and cut-away part points against an uncropped reference. Include static, rotating and moving-camera controls. Require no lost part surface from a crop. |
| 4 | **Distinguish poor signal from a transport timeout.** Show raw cadence and usable depth separately. After warm-up, test tile contrast and local depth validity instead of discarding a whole frame by its mean. Keep a live image and pause fusion on insufficient signal. | Small for status, medium for the filter / high if relaxed indiscriminately. | Score all 140 F gap packets offline for valid part area, phase confidence and pose. Require the dark L2 tail to contribute zero geometry. Measure time to warning, longest frozen preview and time to safe recovery. |
| 5 | **Retrieve relevant keyframes under a time budget.** Index spatially distinct views with coarse shape, normal histograms and optional colour descriptors. Test the top few against the existing independent gates. Expire stale jobs by timestamp. Expected gain is faster returns with fewer long ICP searches. | Medium–large / high for repeated print or symmetry. | Compare candidate recall at four, p95 lost-frame time, longest loss and wrong returns. Force a revisit after passing more than ten colour keyframes. Do not use loop retrieval as its own confirmation. |
| 6 | **Bound frame age.** Use a replaceable latest input plus one in flight for host stereo. Prepare depth and RGB observations concurrently where possible. Keep pose, keyframe and fusion decisions ordered. Preserve recorded pair IDs and raw capture. Keep preview moving during recovery. | Medium / medium. Larger pose steps can increase loss. | Feed recorded timestamps at original cadence with injected 0.75–1.9 s processing delays. Compare newest-only with a two-slot policy. Measure p95 frame age at display and fusion, gaps, skip reasons, lost runs and stop drain. Logged replay alone cannot test queue changes. |
| 7 | **Optimise Hybrid depth first.** Benchmark tiled GPU census matching and phase refinement using the existing CPU path as oracle. Separately test depth-only colour registration, cached undistortion and a checked analytic PnP Jacobian. Move detection/matching to GPU only if end-to-end benefit remains after readback. | Large for GPU, medium for CPU / medium numerical and driver risk. | Time upload, kernels, readback and contention with rendering on integrated and discrete GPUs. Compare invalid pixels, edges, depth bias and final part coverage. Target median total below 47 ms and lower p90 at equal quality. The planned GPU TSDF is downstream of these costs. |
| 8 | **Try chroma as additional evidence.** Add normalized opponent-colour comparisons on stable, unsaturated patches and a small second scale for approach motion. Retain luma and fall back under glare or low saturation. Colour alone cannot disambiguate a printed desk. | Medium / medium white balance and lighting risk. | Compare luma, luma plus chroma and second scale independently at equal feature budget. Use equal-brightness coloured print, greyscale print and glossy controls. Measure unique inliers across the part, incorrect rigid-group wins, pose error and ms. |
| 9 | **Reduce start latency without weakening shutdown.** First time each SET, format transition and first useful frame. Compare current Feature with the existing optional sequence. Prototype selected-mode preview reuse only when stream settings match, preserving identity guard, reader order and safe fallback. | Medium–large / high device-state risk. | Owner runs cold and warm A/B starts below. Compare click-to-valid-depth, retry duration, stop time, modulation and paired-frame rate. Do not remove retries based on the status code alone. |
| 10 | **Offline within-pass loop correction.** Add independently verified, switchable revisit constraints, keep original poses and rebuild from stored frames on a copy. Expected gain is lower accumulated drift on long loops. | Large / high. One false loop can bend the entire pass. | On closed and open paths score held-out surface patches, end-to-start pose, scaled dimension error and changed coverage. Reject worsening corrections. Existing between-pass Align All does not validate these edges. |
| 11 | **Weight only already accepted observations.** Trial bounded uncertainty weights for incidence, depth edge and pose uncertainty. Never let a weak vote bypass a gate. | Medium / high risk of rounding relief or biasing the outer face. | At equal accepted frame IDs compare signed outer error, p95 absolute error, edge retention and hole area. Keep binary rejection for wrong or ambiguous poses. |

## General improvements

**Prior and measured context.** The [open issues](../open-issues.md) already cover manual repairs, AI placement, brush edits, flip tests, test objects and a GPU TSDF. The [through-wall aligner](2026-12-15-thin-wall-align.md) already exists. The private alignment case has seven pass directories and three cleaned PLYs (213130, 253153 and 264994 vertices from the headers). It supplies no tracking truth. The changes below are incremental proposals, all **hypotheses**.

| Rank | Area and expected gain | Cost / risk | Test |
|---|---|---|---|
| 1 | Clean and import. Preflight finite coordinates, cell size and checked bounding area before flood fill. On excessive area preserve input and explain the skipped operation. Correct self-index handling, normalize valid normals and make voxel colour aggregation order-independent. Avoid hangs and unstable selections. | Small–medium / medium if a legitimate large part hits a cap. | Sparse extreme coordinates, NaNs, coincident points, opposing normals and permutations. Bound peak RAM/time. Verify original indices, labels and undo on the shell set. |
| 2 | Scan UI. Reserve a minimum camera area. Collapse the [52–60 pt histogram](../../apps/scancraft/src/distance_histogram.rs#L107) into a thin range strip with on-demand detail on narrow layouts. Keep age, weak-signal, tracking and actual fusion state visible independently. | Small–medium / low, risk of hiding range information. | At 1280 × 720 and 1920 × 1080 with 100% and 150% scaling compare camera pixels, range-reading accuracy, stop-button visibility and time to notice a frozen feed. |
| 3 | Capture and replay. Add a per-stage counter timeline and require an explicit expectation count in audits. Support both filename spellings with conflict detection. Include raw received, modulation veto, queue age, processing and fusion backlog. Make discrepancies such as L2 diagnosable without manually decoding gigabytes. | Small–medium / low, logging overhead. | Verify counters reconcile on L2, both expectation filenames run exactly three checks on L3, and a missing requested file fails. Measure write volume and p95 overhead. Keep all per-frame evidence private. |
| 4 | Align. Expose a cross-section at the weakest constrained direction and leave one strip out when scoring a wall fit. Show how moving along the uncertain direction changes held-out thickness and coverage. Help users spot plausible slides before accepting them. | Medium / medium, small overlaps may have no independent strip. | Use the three cleaned passes, public shell and scraper, plus known sliding offsets. Compare false confident placements, review time and rejection of true fits. Report insufficient evidence explicitly. |
| 5 | Mesh. Compare each output patch against original same-side observations. Highlight unsupported bridges, outward bias and filled recesses separately from watertightness. | Medium / medium near thin walls and unobserved holes. | Use shell screw bosses, scraper rims and synthetic relief from §2. Measure signed deviations, false caps and false alarms on intentionally closed holes. Preserve current mesh until accepted. |
| 6 | Scan storage and fusion. Estimate pending bytes and remaining disk headroom from observed recording and fusion rates. Warn early, offer orderly stop and preserve a replayable prefix. | Medium / medium if throttling blocks a reader. | Simulate slow disk and consumer, verify bounded memory, first missing frame ID, clean stop, reopen and deterministic rebuild. Keep raw recording independent of UI refresh. |

## Owner verification after selection

These are proposed live tests. The release gates still need scanner validation. Follow [HANDOFF §3](../HANDOFF.md) throughout. Use one client, stop normally, wait for the readers to close and never kill a streaming process. Stop the series on abnormal shutdown and follow the documented recovery procedure.

1. With recording enabled locally and space checked, use USB, Hybrid HD General, no AI, and the same lighting. First record a static box for 15 s. Then repeat a 30 s handheld orbit returning to a marked starting view. Use a printed box for Color and an asymmetric shoe or tool for Feature. Record a laser + marker reference separately, check several outer dimensions physically and keep registration landmarks out of the evaluation patches.
2. Repeat each orbit three times. Include a short occlusion and a deliberate return to a different face, then the original face. Note the frame IDs where tracking is lost, where fusion resumes and where doubled edges appear. Repeat once on a plain cylinder or glossy print where an honest refusal is preferable. Keep the table in view for one run and out of view for another.
3. With the scanner fixed, record one indexed revolution in each mode, starting and ending at the same mark. Pause at quarter turns, first with a plain background, then a textured one. Include a pass with no visible support. Check that the part rotates in the estimated trajectory, each face remains present and static edges do not masquerade as part detail.
4. For timing, alternate three matched starts per configuration, cold and warm. Record click, preview close, SET attempts, first raw frame, first usable depth, first paired RGB, ready and stop completion. Change one command option at a time. Include a short view of a low-contrast surface, then return to the print. Compare raw cadence and usable-frame counts.
5. For each change repeat all 13 offline runs and the L3 audit. On synthetic truth count every fused pose outside tolerance and separately report the worst error. On real scans align once using the reserved landmarks, measure signed outer-face bias, p95 absolute point-to-reference distance, reference-to-scan coverage at 0.5 and 1 mm and missing edge area. Inspect suspected returns against original images. Reject any known wrong fusion or crop-induced part loss. Only then compare lost duration, throughput, latency and responsiveness.
