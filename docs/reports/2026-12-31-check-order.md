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
