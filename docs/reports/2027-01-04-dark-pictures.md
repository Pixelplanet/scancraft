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

D also exposed a regression on A1. Small initial pose jumps had cleared the list of suspect keyframes. The new notice spoke sooner than the old one and left a cloud the old one removed. E resets the consecutive motion votes on such a jump but keeps unsupported startup keys pending. Once the pose has turned 20°, the earlier turn stays protected on reset. An interruption or a return of supported tracking still breaks the chain. The final version adds the support boundary described below. No acceptance or simulator limit changed.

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

### Control passes

Baseline, B and E all ran on these twelve inputs. The following values apply to all three. Every frame number, device time, pose component, state and keyframe assignment in the exported logs matched. This preserved 13,923 tracked frames out of 17,118 processed. The final point counts matched. Some intermediate counters for new and accumulated points differed. Cloud coordinates were not compared. C and D were diagnostic runs on the five unlit inputs only.

Errors are the prior independent sticker evaluation at twelve locations around the object, in mm. Dashes mean no calibrated sticker reference was available here. Identical time and pose sequences imply the same errors against any fixed reference for those inputs. The two difficult controls keep their pre-existing losses.

| Input | Tracked / frames | Median / p95 | Final points |
|---|---:|---:|---:|
| C2 | 1211 / 1211 | 0.5495 / 2.3442 | 52365 |
| C3 | 859 / 859 | 1.3076 / 2.0693 | 60930 |
| C60 | 892 / 892 | 0.4152 / 0.6130 | 94829 |
| F2 | 1320 / 1320 | — | 128114 |
| F3 | 1037 / 1037 | — | 795758 |
| F75 | 1211 / 1211 | — | 120787 |
| turn1 | 778 / 2647 | — | 650203 |
| turn2 | 1202 / 2528 | — | 117418 |
| XC | 1087 / 1087 | 0.8909 / 1.9730 | 89006 |
| XCs | 1298 / 1298 | 0.6627 / 1.6009 | 78640 |
| XF | 1353 / 1353 | — | 94089 |
| XFs | 1675 / 1675 | — | 86235 |

### Timing

Medians in ms from separate release runs, baseline → E. Detector includes greyscale conversion and feature description. Colour is the logged colour estimate. Whole frame includes all processing, including the sampled motion check. Paired columns are the median of E minus baseline on corresponding device timestamps. Offline probes timed detection before recording statistics. The runs used the same instrumentation. Background load was uncontrolled.

| Input | Detector | Colour | Paired colour Δ | Whole frame | Paired frame Δ |
|---|---:|---:|---:|---:|---:|
| C2 | 4.79 → 4.90 | 11.63 → 11.70 | 0.06 | 52.60 → 52.50 | -0.30 |
| C3 | 5.05 → 5.05 | 11.68 → 11.73 | 0.08 | 55.10 → 55.90 | 1.20 |
| C60 | 4.47 → 4.57 | 10.79 → 10.90 | 0.01 | 53.80 → 53.30 | -0.50 |
| A1 | 4.96 → 4.81 | 8.28 → 8.04 | -0.24 | 40.70 → 40.00 | -0.80 |
| A2 | 4.84 → 4.58 | 8.73 → 8.39 | -0.41 | 44.90 → 44.00 | -0.10 |
| A3 | 5.16 → 6.54 | 8.44 → 9.79 | 1.31 | 43.20 → 39.30 | -1.90 |
| A4 | 5.21 → 5.50 | 8.89 → 10.46 | 1.34 | 40.60 → 44.00 | 1.80 |
| B1 | 5.02 → 5.05 | 8.69 → 8.81 | 0.12 | 45.60 → 44.00 | -1.90 |
| F2 | — | — | — | 45.10 → 44.70 | -0.40 |
| F3 | — | — | — | 50.20 → 50.00 | -0.40 |
| F75 | — | — | — | 47.90 → 47.40 | -0.40 |
| turn1 | 4.68 → 4.81 | 8.26 → 8.91 | 0.41 | 46.10 → 46.90 | 0.70 |
| turn2 | 5.21 → 5.47 | 9.74 → 10.39 | 0.61 | 54.20 → 57.05 | 2.70 |
| XC | 6.04 → 6.19 | 11.75 → 12.17 | 0.41 | 55.30 → 56.90 | 1.80 |
| XCs | 5.77 → 5.90 | 11.88 → 11.98 | 0.04 | 52.95 → 52.70 | -0.50 |
| XF | — | — | — | 49.00 → 48.10 | -0.90 |
| XFs | — | — | — | 44.00 → 45.30 | 1.20 |

The largest increase in detector median was 1.38 ms and in colour-estimate median 1.57 ms. The largest paired whole-frame median increase was 2.70 ms. These meet the 3 ms picture budget. Subtracting separate whole-frame medians instead gives +3.40 ms on A4, above 3 ms by that measure. This is not a guarantee of live throughput. Several whole-frame medians already exceeded the 47 ms picture interval on the baseline and still do.

## Release verification of E

All tests were release builds with discovery excluded. The app ran with 12 test threads as requested. Builds and replays ran one at a time, waiting for the main session's reservations. No live scanner, capture window or interactive UI test ran. I verified the warning from the pipeline status and log and checked the two UI branches in source.

- Color passed 37 tests including the new dim-print, brightness equivalence and noise checks. SLAM passed 303 with 11 ignored.
- Pipeline passed 299 with 43 ignored and one failure. All 21 colour-geometry tests, nine mock Hybrid tests, 20 mock turntable tests and all 17 still-background, Hybrid notice and still-things tests passed. This includes the new test of a stationary start followed by a trial that rotates without picture proof. The unit tests cover pauses in evidence, reversal, honest turns, jitter and the initial depth-only keyframe.
- The one pipeline failure is the existing handheld after-pass HH_PRINT test. P95 still goes from 1.646 to 0.886 mm against the required 0.823 mm, exactly as in the [previous patch comparison](2026-12-31-check-order.md). The later assertions in that test did not run. I kept its patch and threshold unchanged.
- App passed 1,368 unit tests, ignored 43 and filtered two. Seven timed out waiting for simulated capture under load. All seven passed serially in the same binary without limit changes. The integration test passed. There was no second full parallel run. The app test build warned about an existing unused mut in window_hint_tests.rs on the starting revision.

## 3. C3 drift stability

The first experiment tried two restart seeds on every challenged graph. One removes competing returns at the disputed endpoints, the other removes them across the disputed stretch. Identical seed graphs are solved once. Both restore all links before comparison. A candidate must reject a challenged return, lower the robust cost and preserve every firm step the initial fit kept. Each hidden fold applies the same rule independently.

The private drift-only probe repeated all eight seeds on C3, XC and XCs and the original C2 and C60 controls. All 26 exported input trajectories matched the [reviewed drift comparison](2027-01-03-shape-judge.md) byte for byte. Of the 26 outputs, only C3-11, C3-41 and XC-7 changed. XC-7 got slightly worse. The proposed version therefore keeps the original solve first and retries the complete proof with both seeds only on a round-stability refusal. It keeps the original decision and diagnostics on another refusal. Other failures never trigger a retry.

The last column was replayed on these four inputs. Values are median / p95 sticker error in mm. The other 22 were not rerun with the conditional version. These measurements concern Check Pass drift alone, separate from the live tracking comparisons above.

| Input | Reviewed | Always try both | Only on instability |
|---|---:|---:|---:|
| C3-11 | 1.2653 / 2.0619 | 0.3352 / 0.6658 | 0.3352 / 0.6658 |
| C3-41 | 1.2686 / 2.1018 | 0.3331 / 0.5822 | 0.3331 / 0.5822 |
| C3-7 | 1.2721 / 2.0782 | 1.2721 / 2.0782 | 1.2721 / 2.0782 |
| XC-7 | 0.5454 / 1.1713 | 0.5508 / 1.1879 | 0.5454 / 1.1713 |

C3-11 and C3-41 now pass all four rounds. XC-7 matches the reviewed result byte for byte. C3-7 still refuses. Only one original round and zero two-seed rounds met 1 mm, with three required. No step protection or proof limit was relaxed.

The refinement release suite passed all 44 unit and 46 integration tests with both restart variants, including the review cases for wrong returns and protected steps.

The after-pass integration suite with the conditional solver passed ten tests, ignored nine and reproduced the single HH_PRINT failure at exactly 1.646 → 0.886 mm.

## Final support boundary and recheck

The final version ends the pending weak-print interval immediately if a platter becomes available or the independent picture proof confirms a turn. A later warning must never remove a frame already confirmed this way. The new boundary test passed. The final pipeline unit rerun passed 160 with two ignored. The three notice and still-rule suites passed all 17 enabled tests again. The entire app suite was run on E, before this safeguard and the optional solver change.

I repeated all 17 live-tracking replays with this safeguard and the conditional Check Pass solver compiled in. Every row matched E in frame number, device time, tracking state, pose components and keyframe assignment. All 17 final point counts matched E. Thus the E results in the two tracking tables above also apply to this final version. Below are the timing measurements for that repeat against the same starting revision.

| Input | Detector | Colour | Paired colour Δ | Whole frame | Paired frame Δ |
|---|---:|---:|---:|---:|---:|
| C2 | 4.79 → 4.82 | 11.63 → 11.31 | -0.20 | 52.60 → 49.60 | -3.10 |
| C3 | 5.05 → 5.03 | 11.68 → 11.74 | 0.07 | 55.10 → 55.70 | 0.80 |
| C60 | 4.47 → 4.53 | 10.79 → 10.61 | -0.20 | 53.80 → 50.90 | -2.60 |
| A1 | 4.96 → 5.08 | 8.28 → 8.86 | 0.61 | 40.70 → 43.80 | 3.10 |
| A2 | 4.84 → 4.80 | 8.73 → 9.11 | 0.18 | 44.90 → 47.30 | 2.80 |
| A3 | 5.16 → 6.67 | 8.44 → 9.96 | 1.44 | 43.20 → 40.30 | -1.05 |
| A4 | 5.21 → 5.57 | 8.89 → 10.52 | 1.49 | 40.60 → 43.60 | 2.30 |
| B1 | 5.02 → 5.19 | 8.69 → 9.14 | 0.39 | 45.60 → 45.80 | 0.10 |
| F2 | — | — | — | 45.10 → 43.75 | -1.20 |
| F3 | — | — | — | 50.20 → 49.80 | -0.50 |
| F75 | — | — | — | 47.90 → 47.10 | -0.40 |
| turn1 | 4.68 → 4.96 | 8.26 → 9.24 | 0.87 | 46.10 → 49.50 | 3.40 |
| turn2 | 5.21 → 5.36 | 9.74 → 10.25 | 0.52 | 54.20 → 57.00 | 2.50 |
| XC | 6.04 → 6.27 | 11.75 → 11.91 | 0.11 | 55.30 → 54.70 | -0.40 |
| XCs | 5.77 → 5.91 | 11.88 → 11.73 | -0.21 | 52.95 → 50.90 | -2.20 |
| XF | — | — | — | 49.00 → 48.70 | -0.40 |
| XFs | — | — | — | 44.00 → 44.00 | 0.10 |

The final version meets the per-picture limit on detection and the colour estimate. The largest increases in their medians were 1.51 and 1.63 ms respectively. The broader whole-frame timing exceeded +3 ms on A1 and turn1 in this run. To check load sensitivity I repeated just these two in reverse build order, final first and then baseline for each, without changing code or settings.

| Repeat | Detector | Colour | Paired colour Δ | Whole frame | Paired frame Δ |
|---|---:|---:|---:|---:|---:|
| A1 | 5.05 → 4.98 | 8.77 → 8.72 | -0.08 | 41.80 → 41.70 | -0.10 |
| turn1 | 4.88 → 4.85 | 8.82 → 9.03 | 0.27 | 47.00 → 48.50 | 1.40 |

Neither whole-frame overrun reproduced in the back-to-back comparison. Whole-frame cost varies across runs, so a strict 3 ms whole-frame ceiling on every recording remains unproven. No clouds or recordings were published.

## Recommendation

**Include the weak-print hold and the conditional drift retry in the next scanner test build?** I recommend yes. The two jars and the box no longer keep the stationary start, all control trajectories held, and two unstable C3 corrections returned. In that build, check that adding light and returning to visible print lets the pass recover, and that a well-shaped part can still turn through a blank face. Partial slip like A2 and the C3-7 refusal remain open.

## Hold review

### Good enough before testing

- Simulate a dim start and restore the light after one third of a turn, with and without kept frames. Resume without storing a frame over 3° wrong. With kept frames require a proven return to the kept map through a real turn, otherwise stay lost and direct the user to Continue Pass.
- A platter coming into view can end the hold. A moving minority beside still texture cannot establish a turn.
- Version 4 keeps the old detector without a weak-print hold. Version 5 shares the dim setting between detection and proof.
- Darken the first 20 s of C3 and XC only in replay and compare against stickers. Preserve the A1–A4 and B1 results.

### Repairs and red tests

On 4b10e1dd I ran the new simulator cases with version 4, then the current rules. The two lighting cases use the simulator's box and a deliberately stale pose source. The blind interval is sampled sparsely. At frame 121 the real print is visible again and the source follows its relative turn from a wrong starting angle. In the retained case the fixture supplies a correct absolute anchor only after frame 150. This isolates the release decision from the separate problem of finding the anchor in a real scan.

| Case | Before | After |
|---|---|---|
| Empty trial | Released frame 131 including blind keys 5 and 8, worst 101° | First retained 132, worst 0° |
| Prefix retained | Released frame 131, worst 91° | First new key 164, worst 0°, prefix kept |
| Platter with blank RGB | Stayed held even with simulated platter evidence | Rendered platter detected, first retained 131, worst 0° |
| Version 4 | Detector assertion failed | Legacy detector and no print hold |

The stronger platter test initially failed even with the new release rule. The normal search gives up after 30° and the blind trial can spend that turn before the platter is visible. An empty held trial with no support now restarts the search at most once per second. The test switches to the simulator's visible-table scene and passes its detected region through the estimator. No edits to the turntable filter.

- New sessions and Track Again use version 5. The old detector and notice remain on versions 0–4. In version 5 the Hybrid Color turntable detector and notice share dim adaptation. The existing notice limits are unchanged. Unit tests cover faint corners and a small moving minority on a textured field.
- For an empty pass, discard the entire trial including the confirming interval and start a fresh world on the next picture. This costs those first good pictures but prevents earlier blind keys, their colour views or their coordinate frame from being published. Existing depth-backed picture agreement can establish relative motion here. A detected platter or depth-backed colour anchors can also carry the turn.
- With a retained pass, freeze the colour map after the cut. Reject relative agreement alone. Require depth-backed colour proposals agreeing with the accepted poses against that frozen map, or a shape that holds both historically and on this fit with support, ratio, RMS and visibility passing return limits. The tracker exposes the accepted ratio for that check. At least three supported samples spanning 8° are required. A loss, contradictory verdict, gap over 500 ms or single jump of 8° breaks this chain. Without a return the pass stays lost and the warning directs the user to stop and use Continue Pass.
- Integration points shared with the server are the notice in pipeline/lib.rs and the dim switch and reset in still_background.rs. The proof lives separately in hold_return.rs. No change to joint fitting, colour forgetting, tracker rebuild, closure or Check Pass.

### Recording checks

The first repair required a fifth of all textured patches to agree at every interval. A4 missed the third vote and kept 154,989 points. An independent approximation counted 24 of 127 patches on that interval. The final rule requires one sixth of all textured patches, plus the existing twelve votes, majority of moving votes and spatial extent. These are replay observations on the development passes, not independent validation.

Each cell shows tracking or slow rows / final points. Historical rows still include the pictures taken back.

| Pass | 4b10e1dd | First repair | Final |
|---|---:|---:|---:|
| A1 | 120 / 0 | 68 / 0 | 68 / 0 |
| A2 | 161 / 79,514 | 161 / 79,514 | 161 / 79,514 |
| A3 | 66 / 0 | 66 / 0 | 66 / 0 |
| A4 | 63 / 0 | 167 / 154,989 | 63 / 0 |
| B1 | 56 / 0 | 56 / 0 | 56 / 0 |

A1's last tracked row came at 4.431 s. It dropped the bad start sooner and retained the same empty cloud. A2, A3, A4 and B1 matched every baseline state, pose and keyframe field. The known partial slip on A2 remains.

A test-only replay switch divides the decoded RGB values by eight for the first 20 s before feature preparation. The original recordings stay untouched. Sticker references start at the first pose. Cells show median / maximum full rotation error in degrees and translation error in mm. Both repair runs gave the same rounded measurements.

| Pass and interval | Tracked | Original ° | Dim start ° | Original mm | Dim start mm |
|---|---:|---:|---:|---:|---:|
| C3 first 20 s | 308/308 | 1.45 / 1.93 | 1.10 / 2.59 | 5.09 / 10.59 | 4.97 / 14.33 |
| C3 rest | 551/551 | 2.10 / 3.52 | 4.46 / 8.14 | 10.22 / 16.09 | 21.48 / 45.62 |
| XC first 20 s | 314/314 | 0.86 / 1.28 | 1.10 / 1.42 | 4.20 / 8.27 | 5.13 / 8.41 |
| XC rest | 773/773 | 1.66 / 2.67 | 1.94 / 2.62 | 6.22 / 11.86 | 8.19 / 15.43 |

Neither darkened recording triggered the hold. They test drift through a lighting step, not release. On C3, 476 later frames exceeded 3° or 15 mm versus 54 originally. XC had one such frame versus zero, with no affected stored keyframe. This is a material limitation on C3 even though the stationary-start regression tests pass. A pass moving at the wrong rate can evade this hold.

### Release verification

- SLAM passed 303 tests. Pipeline passed 306 with one failure. All twelve Hybrid notice cases passed. The handheld printed-table after-pass test missed its factor-of-two requirement at 1.646 → 0.886 mm p95, identical to the previous run on this branch. No closure edits or relaxed limits.
- App passed 1,372 unit tests in parallel and one integration test. Two still-crop tests and the near-window hint timed out waiting for simulated capture. All three passed serially in the same binary. The existing unused-mut warning in window_hint_tests.rs remains. Discovery was excluded. No scanner used.
- Test the empty and retained starts separately on the scanner. Confirm that the blind interval never reappears after adding light. With a prefix, a side the scan cannot verify should stay lost and offer Continue Pass. Watch for drift on moving, dimly printed parts even without a warning.
