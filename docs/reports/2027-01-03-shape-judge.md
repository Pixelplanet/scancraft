# Picture evidence for Check Pass

## Frozen criteria

**Good enough:** no run is more than 5 % worse at the median or at 95 % than in your table, nothing that was corrected is refused, nothing that was left alone is moved.

**Good enough (copy into the report and commit before the first number):** (1) C3, XC, XCs, all eight seeds: never more than 5 % worse than the drift check alone at the median and at 95 %, no picture more than 1 mm worse than live. (2) XC and XCs: at least half of the gain of shape over drift is kept at the median, on at least six of eight seeds each.
(3) HC1: 832 keeps its move, 796 and 798 to 800 do not get worse than live by the pictures. (4) Passes without judgeable pictures behave as they do today. Do not move a limit until a pass gets through. If one is not met, say which, and leave the guard as it is.
Develop on seeds 0, 11, 29, 53, then run 7, 17, 41, 71 once.

## 1. Review fixes on recorded passes

Against the D column of [the order comparison](2026-12-31-check-order.md), with the same replay options, injected depth seeds and sticker scoring. Only the drift check ran on the original poses. A private probe recorded its result before reconstruction. No shape decision or fused surface enters the score. Errors are median / p95 in mm. Handheld has no sticker reference, so the two columns count stored transforms or discard flags differing from input. Stored uses saved frames, 0 replays the capture. The last column compares the entire exported trajectory including discard flags to the previous D output.

| Pass and seed | Previous | Reviewed | Previous decision | Reviewed decision | Identical output |
|---|---:|---:|---|---|---|
| C2-0 | 0.5495 / 2.3442 | 0.5495 / 2.3442 | no return | no return | yes |
| C3-0 | 0.3528 / 0.5881 | 0.3528 / 0.5881 | yes | yes | yes |
| C3-11 | 0.3352 / 0.6658 | 1.2653 / 2.0619 | yes | unstable | no |
| C3-17 | 0.3262 / 0.5461 | 0.3315 / 0.5511 | yes | yes | no |
| C3-29 | 0.3246 / 0.5930 | 0.3246 / 0.5930 | yes | yes | no |
| C3-41 | 0.3331 / 0.5822 | 1.2686 / 2.1018 | yes | unstable | no |
| C3-53 | 0.3263 / 0.5525 | 0.3263 / 0.5525 | yes | yes | yes |
| C3-7 | 0.3240 / 0.6609 | 1.2721 / 2.0782 | yes | unstable | no |
| C3-71 | 0.3171 / 0.5879 | 0.3312 / 0.6007 | yes | yes | no |
| C60-0 | 0.4152 / 0.6130 | 0.4152 / 0.6130 | no return | no return | yes |
| HC1-0 | 827 changed | 827 changed | yes | yes | yes |
| HC1-stored | 827 changed | 827 changed | yes | yes | yes |
| HC2-0 | 0 changed | 0 changed | hidden loops | hidden loops | yes |
| HC2-stored | 0 changed | 0 changed | hidden loops | hidden loops | yes |
| HF1-0 | 0 changed | 0 changed | unclear | unclear | yes |
| HF1-stored | 0 changed | 0 changed | unclear | unclear | yes |
| HF2-0 | 730 changed | 730 changed | yes | yes | yes |
| HF2-stored | 729 changed | 729 changed | yes | yes | yes |
| XC-0 | 0.5856 / 1.2067 | 0.5856 / 1.2067 | yes | yes | yes |
| XC-11 | 0.6138 / 1.1022 | 0.6138 / 1.1022 | yes | yes | yes |
| XC-17 | 0.5909 / 1.1586 | 0.5909 / 1.1586 | yes | yes | yes |
| XC-29 | 0.5709 / 1.0689 | 0.5834 / 1.1171 | yes | yes | no |
| XC-41 | 0.6136 / 1.1467 | 0.6136 / 1.1467 | yes | yes | yes |
| XC-53 | 0.5664 / 1.1488 | 0.5683 / 1.1453 | yes | yes | no |
| XC-7 | 0.5508 / 1.1879 | 0.5454 / 1.1713 | yes | yes | no |
| XC-71 | 0.6922 / 1.1475 | 0.6922 / 1.1475 | yes | yes | yes |
| XCs-0 | 0.4778 / 0.8586 | 0.4778 / 0.8586 | yes | yes | yes |
| XCs-11 | 0.6051 / 0.8433 | 0.6051 / 0.8433 | yes | yes | yes |
| XCs-17 | 0.6294 / 1.0509 | 0.6294 / 1.0509 | yes | yes | yes |
| XCs-29 | 0.4964 / 0.7125 | 0.4964 / 0.7125 | yes | yes | yes |
| XCs-41 | 0.5594 / 0.7908 | 0.5594 / 0.7908 | yes | yes | yes |
| XCs-53 | 0.5013 / 1.0583 | 0.5013 / 1.0583 | yes | yes | yes |
| XCs-7 | 0.5355 / 0.9925 | 0.5355 / 0.9925 | yes | yes | yes |
| XCs-71 | 0.5734 / 0.9997 | 0.5734 / 0.9997 | yes | yes | yes |

**Part 1 failed on three of 34 runs.** All input pose exports matched. C3-7, C3-11 and C3-41 lost their corrections at the stability proof. Every other labelled result stayed within 5% on both metrics. No refusal turned into a move. All eight handheld trajectories matched exactly, which cannot establish absolute accuracy or test every possible session boundary. The original seed and replay hooks were local only. The probe saved poses before skipping reconstruction, so the comparison uses those poses and the solver decision, not a rebuilt surface or the probe's movement counter.

### Isolating the restart changes

The next table gives the number of proof rounds within 1 mm out of four, then median / p95 mm. Fewer than three means the stored trajectory was retained. Each diagnostic changes only the noted restart condition in a private build. Endpoints limits disputes to the endpoints of broken steps. Unguarded allows the restart to break a previously kept firm step. Both applies both diagnostic changes. These are drift replays, separate from the single held-out picture-judge evaluation.

| Seed on C3 | Reviewed | Endpoints | Unguarded | Both |
|---|---|---|---|---|
| 7 | 1, 1.272 / 2.078 | 0, 1.272 / 2.078 | 4, 0.322 / 0.594 | 4, 0.324 / 0.661 |
| 11 | 1, 1.265 / 2.062 | 4, 0.335 / 0.666 | 1, 1.265 / 2.062 | 4, 0.335 / 0.666 |
| 41 | 2, 1.269 / 2.102 | 4, 0.333 / 0.582 | 4, 0.326 / 0.576 | 4, 0.333 / 0.582 |

The firm-step protection accounts for seed 7, expansion across an intact stretch for 11, and their interaction for 41. No other review change had to be disabled to reproduce the old scores. Keep both safeguards. I would test two independent restart seeds, one excluding endpoint returns and one excluding returns on the whole stretch. Refit both with all links and require the protected steps to survive. Where neither survives, try a fit constrained to those steps and retain the current refusal if its independent folds still disagree. This is a proposal, not a measured fix. The remainder uses the reviewed solver unchanged.

## 2. Judging moves with pictures

D is the reviewed drift check in part 1, including its refusals. S is shape alone. L is the original placement. For the development runs a private probe recorded D, S, and the per-pair distances. The table scores the alternative selections from these records. Each cell gives median / p95 / largest paired increase over live in mm. Scoring follows the earlier order report, including interpolation of corrections at non-stored rows and exclusion of frames set aside. D input and output transforms matched part 1 in the development runs.

Shape uses no texture. Reserve every original turn and loop candidate pair from drift, even rejected pairs. Reuse the image matcher on the remaining pairs with a 60 pixel window around the original placement. No candidate pose is fitted to these matches. For each same-session pair within 32° direct separation, compare the median 3D distance of the same matched points under the original poses, the proposed poses and both mixed placements. Require eight matches and an original median under 8 mm. This is a conservative limit on what can be assessed, and may miss a real large rescue. The pictures share depth and calibration with shape. The hold-out is by pair, not by entire image.

### Development rules and results

- Divide the stored trajectory into eight successive stretches. Near pairs are at most 16 picture positions apart and distant ones at least 30. Omit the middle band. Require at least three near pairs touching each stretch and a median proposed/original distance ratio at most 1.2. A return can close even while local geometry gets worse. On C3-0, in the fourth stretch 77% of distant pairs improved, but the median near ratio was 1.30.
- **A, direct returns.** Require at least three distant pairs touching the stretch and more than 60% improving.
- **B, also test the seam.** Where there are fewer than three direct returns, require the same vote on returns spanning the stretch and separately on nearby pairs crossing its boundary. The latter must prefer the proposed poses to restoring that stretch alone. This matters for XCs, where the middle is seen only once. A distant return by itself cannot approve that middle.
- Link adjacent stretches if switching at their seam could change the measured step by 1° or 1 mm at either observed centre. Recheck mixed placements after withdrawals until the selection stops changing. Never interpolate a replacement pose. If no shape stretch survives, fall back to D on the original input. Never mix a partial turntable fit with discards dependent on the full fit. When the pictures cannot be used, retain the previous guard. When the pictures select placements, do not refit those placements afterwards.
- The eight letters in a mixed cell run from start to finish. A missed the gain on XCs and even exceeded the error allowance on XCs-0. B advanced alone to the held-out runs. The numerical acceptance limits were unchanged.

| Run | D | S | A | B |
|---|---|---|---|---|
| C2-0 | 0.549 / 2.344 / +0.000 | 0.838 / 2.187 / +2.132 | D 0.549 / 2.344 / +0.000 | D 0.549 / 2.344 / +0.000 |
| C3-0 | 0.353 / 0.588 / +0.201 | 1.177 / 2.566 / +3.126 | D 0.353 / 0.588 / +0.201 | D 0.353 / 0.588 / +0.201 |
| C3-11 | 1.265 / 2.062 / +0.000 | 1.052 / 2.498 / +2.714 | D 1.265 / 2.062 / +0.000 | D 1.265 / 2.062 / +0.000 |
| C3-29 | 0.325 / 0.593 / +0.413 | 1.130 / 2.458 / +2.755 | D 0.325 / 0.593 / +0.413 | D 0.325 / 0.593 / +0.413 |
| C3-53 | 0.326 / 0.553 / +0.304 | 1.279 / 2.850 / +3.694 | D 0.326 / 0.553 / +0.304 | D 0.326 / 0.553 / +0.304 |
| C60-0 | 0.415 / 0.613 / +0.000 | 0.415 / 0.613 / +0.000 | D 0.415 / 0.613 / +0.000 | D 0.415 / 0.613 / +0.000 |
| XC-0 | 0.586 / 1.207 / +0.239 | 0.450 / 0.942 / +0.283 | S 0.450 / 0.942 / +0.283 | S 0.450 / 0.942 / +0.283 |
| XC-11 | 0.614 / 1.102 / +0.352 | 0.448 / 0.955 / +0.277 | S 0.448 / 0.955 / +0.277 | S 0.448 / 0.955 / +0.277 |
| XC-29 | 0.583 / 1.117 / +0.434 | 0.449 / 0.979 / +0.244 | S 0.449 / 0.979 / +0.244 | S 0.449 / 0.979 / +0.244 |
| XC-53 | 0.568 / 1.145 / +0.282 | 0.444 / 0.971 / +0.258 | S 0.444 / 0.971 / +0.258 | S 0.444 / 0.971 / +0.258 |
| XCs-0 | 0.478 / 0.859 / +0.710 | 0.447 / 0.565 / +0.478 | SLLLLLLS 0.623 / 0.961 / +0.320 | S 0.447 / 0.565 / +0.478 |
| XCs-11 | 0.605 / 0.843 / +0.397 | 0.442 / 0.571 / +0.236 | D 0.605 / 0.843 / +0.397 | S 0.442 / 0.571 / +0.236 |
| XCs-29 | 0.496 / 0.712 / +0.487 | 0.451 / 0.578 / +0.316 | D 0.496 / 0.712 / +0.487 | S 0.451 / 0.578 / +0.316 |
| XCs-53 | 0.501 / 1.058 / +0.498 | 0.447 / 0.572 / +0.242 | D 0.501 / 1.058 / +0.498 | S 0.447 / 0.572 / +0.242 |

### Handheld check

Keep the existing isolated-turn rejection. Group the remaining moves at safe seams. For groups moving any surface more than 3 mm, require three pairs, over 60% improving and a median improvement over 0.1 mm. Each large move needs an endpoint within three indices in the same group. Re-evaluate the groups against the actual retained neighbours. A doubtful move reverts to the stored pose. A frame already set aside remains out.

HC1 stored, actual worker, both variants share the handheld rule. The 792–819 group had 18 qualifying pairs but lacked coverage at three large moves. The 821–833 group had six pairs and adequate coverage. The seam at 820–821 changed the step by 0.37 mm at the observed centres. The worker moved 764 frames by at least 0.05 mm, set five aside, and kept the 38.23 mm move on 832. The 17.24° spike at 796 stayed discarded at its original pose. Frames 798–800 stayed exactly at their original poses. The worker took 50.77 s for 834 frames.

The following independent picture checks reuse the time-paired exposure matches from the previous report. The compared transforms for these endpoints are unchanged from the indicated live or shape result. These are median gaps in mm. The matcher did not have saved pictures at every keyframe and never consulted these diagnostic exposures.

| Frames | Matches | Live | Original shape | Selected |
|---|---:|---:|---:|---:|
| 796–800 | 36 | 4.184 | 14.979 | 796 excluded |
| 798–799 | 32 | 1.492 | 5.912 | 1.492 |
| 798–800 | 34 | 1.879 | 6.642 | 1.879 |
| 799–800 | 80 | 0.567 | 0.971 | 0.567 |
| 823–832 | 21 | 9.781 | 0.583 | 0.583 |
| 829–832 | 36 | 2.301 | 0.585 | 0.585 |

There is a cost. On 797–798 the original shape proposal reduced 3.818 to 0.644 mm across 29 matches. Reverting the group gives up that improvement.

### Held-out result

The worker matched the selected development trajectory on all three seed-0 replays, including every exported pose and discard flag. Then B ran once on each of the twelve held-out inputs. Timing is worker wall time and excludes replay. Shape is the prior shape-only reference. For every S choice the worker's entire trajectory matched that reference. For every D choice it matched the reviewed drift-only run. The acceptance calculation used unrounded numbers.

| Pass | Reviewed D | Shape | Worker B | Seconds |
|---|---:|---:|---:|---:|
| C3-17 | 0.331 / 0.551 / +0.267 | 1.265 / 3.050 / +3.923 | D 0.331 / 0.551 / +0.267 | 53.8 |
| C3-41 | 1.269 / 2.102 / +0.000 | 1.114 / 2.480 / +3.115 | D 1.269 / 2.102 / +0.000 | 34.2 |
| C3-7 | 1.272 / 2.078 / +0.000 | 1.136 / 2.561 / +3.158 | D 1.272 / 2.078 / +0.000 | 31.4 |
| C3-71 | 0.331 / 0.601 / +0.176 | 1.160 / 2.593 / +3.209 | D 0.331 / 0.601 / +0.176 | 52.7 |
| XC-17 | 0.591 / 1.159 / +0.249 | 0.451 / 0.963 / +0.254 | S 0.451 / 0.963 / +0.254 | 44.8 |
| XC-41 | 0.614 / 1.147 / +0.343 | 0.448 / 0.958 / +0.215 | S 0.448 / 0.958 / +0.215 | 46.8 |
| XC-7 | 0.545 / 1.171 / +0.229 | 0.453 / 0.958 / +0.216 | S 0.453 / 0.958 / +0.216 | 46.8 |
| XC-71 | 0.692 / 1.148 / +0.367 | 0.448 / 0.954 / +0.201 | S 0.448 / 0.954 / +0.201 | 51.9 |
| XCs-17 | 0.629 / 1.051 / +0.986 | 0.450 / 0.577 / +0.228 | S 0.450 / 0.577 / +0.228 | 26.8 |
| XCs-41 | 0.559 / 0.791 / +0.435 | 0.445 / 0.578 / +0.340 | S 0.445 / 0.578 / +0.340 | 26.2 |
| XCs-7 | 0.535 / 0.993 / +0.749 | 0.452 / 0.586 / +0.126 | S 0.452 / 0.586 / +0.126 | 25.8 |
| XCs-71 | 0.573 / 1.000 / +0.590 | 0.457 / 0.581 / +0.114 | S 0.457 / 0.581 / +0.114 | 28.0 |

**24/24** within both error limits, largest increase 0.4781 mm on XCs-0. All **8/8 XC** and **8/8 XCs** retained the entire median improvement of shape. All eight C3 runs kept D, including the three refusals documented in part 1. This passes the judge comparison against the reviewed solver. It does not repair the three regressions against the earlier solver.

The app uses the original view spacing for passes with more than 300 pictures to avoid taking just the first 300. Shorter passes include the normally thinned pictures for voting. The worker runs used the short-pass path. The CLI and card now say when pictures judged the proposed placements without a subsequent drift fit.

### Handheld follow-up and controls

Two existing simulator tests caught a regression after the held-out runs. The continued-pass repair and the surface movement test both need a group to turn together by 6°. Applying the same rigid transform to both points preserves their distance. Even perfect internal matches cannot distinguish the two placements.

For handheld only, if at least three frames move over 3 mm and **all** such corrections agree with the first within 1° and 1 mm at both observed centres, only pairs across the moving block can veto the whole repair. A veto needs at least three pairs, over 60% worsening and median worsening over 0.1 mm. Otherwise the original shape proof and drift check stand. This leaves an unobservable common move dependent on those original checks. A varying correction such as HC1 still needs local evidence. I did not repeat the held-out seeds.

Five production control runs reported pictures too dark for drift checking. F2 (421 frames), F3 (763), F75 (457), XF (1,041) and XFs (572) had zero changes to poses or discard flags.

## 3. Shape timing

I timed progress callbacks on one isolated release run per version and input, starting after three seconds below 15% overall CPU use, at below-normal priority on eight logical processors. Other laptop activity during the runs was uncontrolled. Pair time includes both selection and registration. Shape runs from the first progress event through Done. Total covers Check Pass, excluding replay and loading. All times are seconds.

HC2 repeated the initial registrations on its strict retry. The first attempt now keeps its first-round ordered pair list and fit results alive until retry or return. A strict retry starts at the same stored poses and consumes those results only for an identical list. Acceptance, solving and all subsequent rounds run again. C3 had no retry.

| Input | Frames | Pairs before → after | Shape before → after | Total before → after | After per 1,000 |
|---|---:|---:|---:|---:|---:|
| HC2 stored | 1,157 | 101.94 → 57.84 | 110.67 → 63.90 | 125.83 → 78.37 | 67.73 |
| C3-0 | 657 | 28.86 → 24.26 | 29.92 → 25.23 | 54.09 → 49.02 | 74.61 |

On HC2 the first pair phase of the retry went from 32.97 s to 0.61 s. Even C3 ran faster despite no reuse, so the entire wall time difference cannot be attributed to caching. Neither run meets 60 s per 1,000 frames. For both inputs the exported transform files matched byte for byte and the only differing JSON field was elapsed seconds. I did not compare internal floating-point intermediates or reconstruct clouds.

## Verification

Release tests excluded discovery. The Windows app suite with 12 test threads passed 1,329 tests, failed eight, ignored 43 and filtered two. Six failures timed out waiting for capture. The other two exposed the handheld regression above. After the fix all eight passed serially with their original assertions and time limits. The app integration test passed separately. I did not repeat the whole parallel suite. No live scanner or interactive UI test ran.

HC1 stored was repeated after the rigid-repair change and caching. All frame records matched the first worker run. Only the colour summary text and elapsed seconds differed.

The refine release suite passed 44 unit and 46 integration tests both before and after caching. All five focused app evidence tests passed on the final code, including the shared rigid repair, partial handheld coverage, sparse turntable evidence and seam checks.

## Recommendation

**Keep the picture judge and strict-retry cache while investigating the three C3 drift refusals separately?** I recommend yes. The judge retained the XC and XCs gains without worsening C3 against reviewed drift. The three earlier corrections still need a separate stability fix that preserves the review protections.
