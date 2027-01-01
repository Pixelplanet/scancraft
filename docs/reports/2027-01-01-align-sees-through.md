# Can the scanner's free space rule out a wrong placement?

Base `ab039431` on `agent/align-judge`. See [the missing ends](2026-12-31-align-missing-end.md).

## Checklist

- [x] Record the rules before measurement.
- [ ] Give the original scenes views and measure the truth and rivals on 9 + 12 + 60 cases.
- [ ] Decide whether the evidence separates right from wrong before building the judgement.
- [ ] Record the outcome of each rule, remaining work and checks for real recordings.
- [ ] Check the alignment tests and workspace, update issue 2.10.

## Rules, fixed in advance

1. The nine and the twelve cases of the report, with views: the right placement (2 degrees, 1 mm) first in at least 7 of 9 and 10 of 12. None wrong and Good.
2. 240 new cases, seeds never used before, run **once**, at the very end, after the last change: wrong and Good at most 2 (say how many the base has on the same cases); no placement that is right on the base becomes wrong; right and Good at least as many as on the base.
3. Without views, every result equals the base to the bit: the synthetic catalogue (`examples/align_all_scenes.rs`, `align_consistency.rs`), the 480-case sweep, and all ignored `real_data*` tests with `tools/testdata/fetch.sh revo-scraper-v1` and `revo-shell-v1` (`testdata/README.md`; the scraper tests read `SCANCRAFT_SCRAPER_DATA`, the others `SCANCRAFT_ALIGN_DATA`; with a wrong variable they skip and still show "passed" in 0.00 s).
4. The hard cases above: no right placement is contradicted.
5. Time with views: an ordinary pair (Good at once) at most 5 % longer, a doubtful pair at most 1.5 times. Two runs give the same bits.
6. One test through the app with the simulator: a part scanned, turned over, scanned again, saved, reopened, Align All: right, with the views in use.

No limit moves until a case gets through. If a rule is not met, name it, and leave the code so that nothing gets worse than on the base.
