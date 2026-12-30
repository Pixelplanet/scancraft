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
