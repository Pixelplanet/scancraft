# Checking isolated loop errors

## Frozen acceptance rule

Your seeds 0, 11, 29 and 53 are the ones to work with. **Seeds 7, 17, 41 and 71 are held out:** run them once, with the finished version, and report them whatever they say. All of them for C3, XC and XCs; for the rest as recorded.

1. C3, XC, XCs, each held-out seed: 95 % error at most 0.7 times what it was, and at most 0.8, 1.4 and 1.3 mm. Median and worst picture not worse than before.
2. In all runs of C3, XC, XCs together: no picture that the correction itself made worse by more than 1 mm.
3. The gain stays: on each of the twelve old runs the median and the 95 % error at most 10 % above those of 17d52a3c.
4. Every pass that was left alone before (C2, C60, the Feature passes, the interrupted ones, HC2, HF1) is left alone to the last bit, or corrected and not worse (0.05 mm at the median, 0.1 mm at 95 %).
5. HC1 and HF2 (handheld, no reference): the comparison of your report again, distance and scatter at most 5 % worse.
6. Simulator: `ap_four_states` and `ap_random_20` as before or better, none with repeating print changed. Add a scene with one planted wrong loop beside right ones: it must fail on 17d52a3c.
7. At most 60 seconds and 1 GB for 1 000 stored pictures.

Do not move a limit until a pass gets through. If one is not met, say which and stop after part 1.

## Why the wrong link won

In a paired replay of C3 seed 29 I removed only the return between views 23 and 84 before solving. Both runs used the original solver. The picture at view 23 had 1.800 mm live error.

| Measurement | All links | Without this return | Final solver |
|---|---|---|---|
| Error at that picture, mm | 2.997 | 0.551 | 0.479 |
| Whole pass p95, mm | 0.718 | 0.702 | 0.593 |
| Whole pass maximum, mm | 2.997 | 2.438 | 1.327 |
| Pictures above 1.5 mm | 9 | 5 | 0 |

The return fit 73 of 77 matches, covered 74% of the compared surface and had a rival ratio of 0.233. It finished with a gap of 0.0082 mm and weight 0.996. The four local surface links touching view 23 ended at weights 0.005–0.009. Both live steps had about 1.18 mm error and weights near 0.01. Removing the return restored those four weights to 0.825–0.969 and the step weights to 0.985 and 0.992. The other end, view 84, already had step weights near 0.9.

The solver measures disagreement in units of each link's uncertainty. Precise fitted links exert a strong pull. Their robust cut starts at 300 and falls through 60 and 12 to 5. The live steps have a cut of 4 from the start. Once a precise wrong return has pulled a view out of place, the step and local links lose almost all influence. By the time the final cut applies, the return agrees closely with the displaced view.

## What changed

The solver tries one additional starting point when a return above weight 0.3 touches a step below 0.3. It temporarily omits those returns together and solves from the original poses. It then puts them all back and fits at the final cut. It accepts the alternative only when the full graph's bounded Geman–McClure cost falls and a challenged return loses support (weight at most 0.3). The final weight of 23–84 fell to 0.00000049. This also found a second problem at 34–95, whose final weight fell to 0.000048. All original links count in the proof. Each proof fold decides independently using only its visible links. The fit uses neither a turn axis nor a speed.

The planted test puts a precise wrong return among good ones on a 450° chain. On the original solver it failed with 2.693 mm peak displacement. The test requires less than 0.5 mm and low weight for the planted loop. The existing tracking-jump and session-boundary tests also run.

## Measurements

The rule was committed in 4933751b before measurement. The final solver is e3f4237d. The runs use version 4 live tracking and the previous offline replay options. Seed 0 means as recorded. Dark means the 150:60:400 interruption. Error triples give median / p95 / maximum in mm against the sticker reference across all placed pictures. The largest increase is the maximum paired change per picture. The previous column uses 17d52a3c. The held-out ratio divides corrected p95 by live p95. Decisions use unrounded values.

### Development recordings

|Pass|Seed|Live|After|Previous median / p95|Largest increase|Over 1 mm|Result|
|---|---|---|---|---|---|---|---|
| C3 | 0 | 1.3076/2.0693/2.4284 | 0.3528/0.5881/1.2152 | 0.3559/0.6584 | 0.2010 | 0 | pass |
| C3 | 11 | 1.2653/2.0619/2.5667 | 0.3352/0.6658/1.3239 | 0.3481/0.7129 | 0.2974 | 0 | pass |
| C3 | 29 | 1.3022/2.1462/2.6861 | 0.3246/0.5930/1.3267 | 0.3286/0.7182 | 0.4127 | 0 | pass |
| C3 | 53 | 1.5153/2.5594/3.1925 | 0.3263/0.5526/1.1074 | 0.3217/0.5789 | 0.3042 | 0 | pass |
| XC | 0 | 0.8909/1.9730/2.6777 | 0.5856/1.2067/1.7410 | 0.5856/1.2067 | 0.2394 | 0 | pass |
| XC | 11 | 0.9075/1.9899/2.9375 | 0.6139/1.1022/1.5862 | 0.6139/1.1022 | 0.3525 | 0 | pass |
| XC | 29 | 0.8784/2.0414/2.9095 | 0.5709/1.0689/1.6214 | 0.5834/1.1170 | 0.2084 | 0 | pass |
| XC | 53 | 0.8462/1.9852/2.9305 | 0.5663/1.1489/1.7584 | 0.5896/1.1836 | 0.2837 | 0 | pass |
| XCs | 0 | 0.6627/1.6009/1.9820 | 0.4778/0.8586/1.5323 | 0.4778/0.8586 | 0.7101 | 0 | pass |
| XCs | 11 | 0.7156/1.5581/1.8996 | 0.6050/0.8433/1.2179 | 0.6050/0.8433 | 0.3966 | 0 | pass |
| XCs | 29 | 0.6251/2.5117/2.7168 | 0.4964/0.7125/0.9460 | 0.4964/0.7125 | 0.4870 | 0 | pass |
| XCs | 53 | 0.7118/1.6870/2.1747 | 0.5013/1.0584/1.2971 | 0.5013/1.0584 | 0.4976 | 0 | pass |

### Held-out recordings

|Pass|Seed|Live|After|p95 ratio|Largest increase|Over 1 mm|Result|
|---|---|---|---|---|---|---|---|
| C3 | 7 | 1.2721/2.0782/2.5964 | 0.3240/0.6610/1.2846 | 0.3181 | 0.1896 | 0 | pass |
| C3 | 17 | 1.7834/2.6661/3.2667 | 0.3262/0.5461/1.0700 | 0.2048 | 0.2608 | 0 | pass |
| C3 | 41 | 1.2686/2.1018/2.6388 | 0.3331/0.5823/1.2692 | 0.2770 | 0.2198 | 0 | pass |
| C3 | 71 | 1.2758/2.1144/2.6235 | 0.3171/0.5879/1.1618 | 0.2780 | 0.2096 | 0 | pass |
| XC | 7 | 0.8374/2.0009/3.0005 | 0.5508/1.1879/1.5942 | 0.5937 | 0.2557 | 0 | pass |
| XC | 17 | 0.8685/2.0012/2.9993 | 0.5909/1.1586/1.6838 | 0.5789 | 0.2492 | 0 | pass |
| XC | 41 | 0.9013/2.1416/3.1736 | 0.6136/1.1467/1.6701 | 0.5355 | 0.3434 | 0 | pass |
| XC | 71 | 0.8417/2.1017/3.1389 | 0.6922/1.1475/1.6837 | 0.5460 | 0.3675 | 0 | pass |
| XCs | 7 | 0.7751/2.0753/2.3241 | 0.5355/0.9925/1.4164 | 0.4782 | 0.7493 | 0 | pass |
| XCs | 17 | 0.6309/2.3289/2.4880 | 0.6294/1.0509/1.5457 | 0.4512 | 0.9860 | 0 | pass |
| XCs | 41 | 0.6361/2.4503/2.6816 | 0.5594/0.7908/0.9674 | 0.3227 | 0.4346 | 0 | pass |
| XCs | 71 | 0.7233/2.3251/2.5187 | 0.5734/0.9997/1.3310 | 0.4300 | 0.5901 | 0 | pass |

### Controls and interruptions

|Pass|Decision|Identical CSV|Live|After|Largest increase|Over 1 mm|
|---|---|---|---|---|---|---|
| C2-0 | NeverCameBack | True | 0.5495/2.3442/2.7908 | 0.5495/2.3442/2.7908 | 0.0000 | 0 |
| C60-0 | NeverCameBack | True | 0.4152/0.6130/0.8190 | 0.4152/0.6130/0.8190 | 0.0000 | 0 |
| C2-dark | TooFewPictures | True | 0.1600/0.4054/0.5336 | 0.1600/0.4054/0.5336 | 0.0000 | 0 |
| C60-dark | TooFewPictures | True | 0.1513/0.3289/1.2851 | 0.1513/0.3289/1.2851 | 0.0000 | 0 |
| C3-dark | NeverCameBack | True | 0.4090/0.8625/1.1235 | 0.4090/0.8625/1.1235 | 0.0000 | 0 |
| XC-dark | Corrected | False | 0.6627/1.7112/2.4435 | 0.5224/1.1182/1.5164 | 0.4421 | 0 |
| XCs-dark | Corrected | False | 0.6383/1.7512/2.0859 | 0.4844/0.8153/1.0224 | 0.3857 | 0 |
| F2-0 | NeverCameBack | True | - | - | - | - |
| F3-0 | LoopsUnclear | True | - | - | - | - |
| F75-0 | NeverCameBack | True | - | - | - | - |
| XF-0 | LoopsUnclear | True | - | - | - | - |
| XFs-0 | LoopsUnclear | True | - | - | - | - |
| HC1-0 | Corrected | False | - | - | - | - |
| HC2-0 | NotProven(hidden_loops) | True | - | - | - | - |
| HF1-0 | LoopsUnclear | True | - | - | - | - |
| HF2-0 | Corrected | False | - | - | - | - |

## Handheld comparison

There is no handheld reference. I used the same fixed alignment and part boxes as in the previous measurement. For each direction I took nearest points within 3 mm whose normals agree within 45°, then averaged the two directions' medians and p90s. Scatter is the median RMS from local quadratic fits in 2 mm neighbourhoods at up to 10,000 sampled part points.

| Corrected | Distance median / p90 mm | Common share | HC1 scatter mm | HF2 scatter mm |
|---|---|---|---|---|
| Neither | 0.19837 / 0.38854 | 84.53% | 0.50610 | 0.53545 |
| HC1 | 0.19843 / 0.38408 | 84.44% | 0.51744 | 0.53545 |
| HF2 | 0.19944 / 0.40282 | 84.22% | 0.50610 | 0.54131 |
| Both | 0.19834 / 0.38216 | 84.64% | 0.51744 | 0.54131 |

The largest increases were 0.54% at the median, 3.67% at p90 and 2.24% for scatter. These compare against the original clouds.

## Simulator controls

The first restart experiment accepted any lower full cost. On HH_PRINT this lowered the cost from 214.58 to 211.78 but moved error around the turnaround. All 19 challenged returns retained weight above 0.68. Its p95 went from the previous 0.886 to 0.929 mm. Requiring an actual loss of loop support restored the previous 0.886.

The additional factor-of-two assertion still requires at most 0.823 mm from a live 1.646 mm. I kept the threshold and moved it after the surface and cancellation checks so those still run. The older server result depended on the image matcher. In a separate diagnostic I substituted just the earlier 11 by 11 centre-weighted patch alignment (sigma 1.7 pixels) in closure's two callers, keeping live tracking and the new solver fixed. With the same live 1.396 / 1.646 mm and 21 returns, the current uniformly weighted 13 by 13 patch gave 0.645 / 0.886 mm and the earlier patch gave 0.333 / 0.543 mm. This reproduces the old result to about 0.01 mm. The diagnostic was removed. It does not establish that the earlier patch is better across recordings.

The repeating-cylinder controls now use the simulator's noisy depth and calibrated colour at 43 known poses spaced by 10.8°. They isolate pair validation from live losses. The live capture tests still exercise the full pipeline. Of 50 candidates, zero loops survived with the rival check, 33 survived without it, and two were wrong by over 30° with both rival and drift checks off. These controls demonstrate the need for the checks on this scene. In a separate search for a suitable control, at 4.5° per input frame live tracking lost 23 of 103 frames and one loop survived even with the rival check. Rival rejection is not universal.

## Release checks and decision

All 24 four-state rows and 20 random rows match the previous report at printed precision, including the decisions. Closure changed no repeating scene. The two suites had 66 and 157 fitted loops respectively, none above 1° or 2 mm. Seven random scenes were corrected. The random suite passed. The four-state run failed only its additional HH_PRINT target. The normal refine tests passed 85 of 85. Pipeline had 247 passed, 34 ignored and one failure, the same HH_PRINT target. Determinism, coverage of all 10,903 previously covered surface cells, cancellation and both rival controls passed. All tests used release builds with discovery excluded.

The existing 1,000 stored frame test took 0.65 s on eight workers (210 colour pictures, 339 near links and five returns). It reached the proof and refused on hidden returns. On Windows the process working set sampled just before closure was 1,178 MB and during closure at most 1,044 MB. Even the whole process high-water mark including rendering minus the pre-call sample was under 697 MB. This bounds additional resident memory for this test. I did not measure total allocations or 1,000 independent RGB views.

All seven precommitted criteria passed. Rule 6 compares against 17d52a3c, including its HH_PRINT miss. The closest case was XCs seed 17 at +0.986 mm for one picture, leaving only 0.014 mm margin. All four held-out seeds ran once on each of the three recordings. These are perturbations of existing recordings. They do not measure performance on new objects. The replay queue waited through shared-machine reservations. Timings are local observations.

## Check Pass in the app

Commit 731d62a1 uses the existing manual Check Pass action. It checks shape on the private copy and applies any shape repairs to the frames and their colour pictures there. It then checks returns using those positions, even if shape could make no repair. It keeps marker and laser exclusions. A pass lacking free-space data can now reach the colour check when it has enough pictures and eligible frames. The check never runs on Stop.

The preview shows the median gap where views met, or gives the reason the pictures could not confirm a correction. That gap measures agreement of views, not error against ground truth. Use the Result replaces the frames, recalibrated picture poses and rebuilt points in one undo step. An optional pair of gap measurements in the existing check record supplies the inspector text. Older records default to no gap.

Three simulator tests failed on the previous app and passed with the change. One checks the colour answer after repairing a turned group by shape, including projection of moved points back to the same pixels. Another checks the answer for a short pass. The third uses a printed cylinder, the simulator with the POP 4 mode table and a copy stripped of stored free-space views. In a targeted run it captured 155 frames and 38 pictures, with a reported gap of 6.99 mm falling to 0.06 mm. The workflow covers preview, Reject, Use the Result, Undo, Redo, saving and reopening a project and a bundle, continuing for 20 frames and running Track Again to its proposal. The reopen comparison waits for background colour projection to finish on the live layer. Comparing it prematurely gave a different colour hash. The finished layer, frame poses and picture poses matched on reopen.

The full Windows release app suite with 12 test threads and discovery excluded passed 1,312 unit tests and one integration test, with 42 ignored and two filtered out. No scanner, visible window or installer was used. The recorded-pass tables measure closure on live poses. The combined shape-then-colour app workflow was exercised on the simulator. The separate pipeline HH_PRINT failure documented above remains open.

**Recommendation** — Should we test the combined check as a manual preview on new printed objects before considering a release?

## Review fixes

Two reviews ran on the joined branch: one of the drift correction in `scancraft-refine`
(`closure/`), one of Check Pass in the app. Every finding was checked in the code. What held
was fixed with the smallest change, each fix with a test that was run against the old code.
Nothing was made to accept more than before.

### Drift correction (scancraft-refine, commit afd335d4)

- The synthetic bridge `live_step_links` inserts between two capture sessions is soft now
  (same-session steps stay firm). It was marked firm, so a continued session that started more
  than about 5.5 mm off made `solve_consensus` drop the very return that tied the sessions
  together. `cross_session_bridges_are_soft_and_same_session_steps_are_firm` fails on the old
  code (it asserts the bridge is not firm); `cross_session_bridge_keeps_the_return_that_ties_the_sessions`
  pins the safety property and passes on the old code too — a safety pin, said so in its comment.
- `solve_consensus` no longer jumps from an accurate first fit into a worse basin: a retry is
  accepted only when no firm step that held in the first fit loses its weight in the retry, and
  a run of views connected by intact firm steps with two or more disputed views is disputed as
  a whole, so agreeing wrong returns on consecutive views are challenged together.
  `agreeing_wrong_returns_on_consecutive_views_are_challenged_as_a_stretch` pins the stretch
  rule; the proof refuses that construction on the old code as well (safety pin, said so in its
  comment). The basin-jump invariant itself has no discriminating test: the review's exact
  reproductions could not be rebuilt in this sandbox.
- Rejected outlier loops no longer count as a multi-turn cross-check:
  `has_multi_turn_cross_check` now sees only loops the solve kept (weight above 0.3), so dead
  loops cannot switch off the `single_overlap_drift` bound.
  `rejected_outlier_loops_do_not_count_as_a_multi_turn_cross_check` fails on the old code (the
  outliers let the biased pass through there).
- A fold solve that fails without a cancel now fails the proof (`NotProven("solve_failed")`)
  instead of silently dropping that fold's hidden loops. No discriminating test (the path is
  rare).
- Left for the owner: the review's cost-weight cases (a bad return elsewhere subsidising the
  drop of a good one; a single-view glitch) — changing the weights would make the correction
  accept more; the hold-out proof reading full-solve loop weights and skipping fold-exclusive
  views — strengthening the proof changes acceptance broadly and needs measurement on real
  passes; two agreeing wrong returns where the retry is refused outright.

### Check Pass in the app

- On a pass Track Again made, the rows the check matches pictures against now come from the
  run's own map (`row_frames`: every stored frame by session and device time — the device clock
  is shared by live and replay) with a sentinel frame number no picture has, so everything
  matches by device time instead of by frame number. Such a pass keeps the live log, but its
  frames and pictures are the new run's, numbered by that run; on a real scanner the two counts
  differ by tens of frames, so a picture could be paired with a frame tens of frames away, and
  a stored frame the live scan skipped had no row at all (fallback: session 0, own id, time 0,
  so the colour correction gave it about the first view's correction — nothing — while its
  neighbours moved).
- `colour_step_on_a_tracked_again_pass_reaches_frames_the_log_does_not_name` injects a smooth
  6° drift (frames and pictures together, as real tracking drift moves both) and deletes the
  log rows of ten drifted frames: it fails on the old code (the deleted frames keep their drift
  while their neighbours are corrected) and passes now.
- `colour_step_on_a_tracked_again_pass_matches_pictures_by_time` raises the pictures' frame
  numbers by 17 with the same injected drift. Honest limit, also stated in the test: it passes
  on the old code too — the simulator's smooth cylinder is rotationally symmetric, so a picture
  paired with the wrong frame still sees a consistent surface, and the old code's 150 ms time
  fallback rescues the rest. It pins the time-pairing path against regressions; demonstrating
  the wrong-number harm itself needs a real, asymmetric recording.
- Caveats of the rows change: a colour picture that lags its depth frame by more than 150 ms
  finds no partner on a tracked-again pass and is skipped (the safe direction), and projects
  saved before `row_frames` was kept keep the old behaviour.
- The card says "Changed. N frames moved" (was "moved to a better place" — a stretch the check
  could not judge stays as it was). The updated
  `round2_card_sentences_use_the_apps_own_numbers` fails on the old code.
- When the colour step corrected and shape had refused, the card said only "Shape alone gave no
  correction" and never named the reason. It now paints the refusal reason next to that line.
  `card_shows_the_shape_refusal_reason_when_colour_corrected` fails on the old code.
- Left for the owner: (a) "could not be checked" and "left where they were stored" are still
  forced to zero when the colour step corrected — no simulator scenario produces shape's
  NotChecked groups together with a colour correction (whenever shape changes frames the colour
  proof refuses; whenever shape refuses early the report holds no groups), so the fix could not
  be given a test that fails without it and was left out; a real pass like the reviewer's is
  needed. (b) The shape report's `left_why` note stays hidden when colour corrected (same
  reason, and ambiguous: colour may have moved those frames). (c) Hand-turned / object-only
  passes are still not excluded from Check Pass (the review did not show harm). (d) The card
  still does not hint at a live slip between two frames that stays. (e) The Linux failure of
  `mock::existing_picture_tests::existing_scene_pixels_survive_extra_print_options` is
  pre-existing (pinned pixel hashes differ from this machine's maths; not caused by the join)
  and needs a Windows run.

Test memory: the two new `colour_step_on_a_tracked_again_pass_*` tests peak at about
5.3 GiB RSS each on the 8 GiB build sandbox (the pre-existing 155-frame colour test
`colour_return_can_correct_a_pass_that_shape_cannot_judge` peaks at 3.4 GiB). They pass
alone but are OOM-killed when run in parallel there; slimming their scene (fewer frames)
is an open option if the suite machine is tight.

The known `handheld_printed_table_corrects_is_deterministic_preserves_surface_and_cancels_fast`
failure (HH_PRINT factor of two) was left untouched, as briefed.
