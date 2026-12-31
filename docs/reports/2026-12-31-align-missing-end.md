# Align: the right place when a turned-over part misses one end

Date: 2026-12-31. Branch: `agent/j-20261231-105926-d2be`, from `6de4ef1c` (`agent/next-0103`).
Crate: `crates/scancraft-align`.

## Checklist

- [x] Rules copied and committed before the first number
- [ ] Cause checked
- [ ] Nine cases of 2.10 identified, twelve new cases made (fixed seed), measured before
- [ ] Search built
- [ ] Rule 1 measured
- [ ] Rule 2 measured
- [ ] Rule 3 measured
- [ ] Rule 4 measured
- [ ] Rule 5 measured
- [ ] `scancraft-align` tests pass
- [ ] `docs/open-issues.md` 2.10 up to date

## Rules, fixed in advance

1. The nine wrong-and-Good cases of 2.10 (from the 480 the rule had never seen; `tests/align_honest.rs`,
   `examples/align_honest`), and twelve new ones made with a fixed seed (elongated parts with different
   ends, 10 to 35 % of one end missing in one scan, turned over; four of them nearly symmetric): the right
   placement (within 2 degrees and 1 mm) comes out first in at least 7 of 9 and 9 of 12.
2. Real data: `tools/testdata/fetch.sh revo-scraper-v1` and `revo-shell-v1`, then all ignored
   `real_data*` tests with their variables (the scraper tests read `SCANCRAFT_SCRAPER_DATA`, the others
   `SCANCRAFT_ALIGN_DATA`; with a wrong variable they skip and still show "passed" in 0.00 s, so look at
   the times). Every one green, limits unchanged.
3. No placement that is right today becomes wrong or loses its Good on the synthetic catalogue
   (`examples/align_all_scenes.rs`, `align_consistency.rs`, `tools/eval/`). No wrong placement gains a Good.
4. An ordinary pair (Good at once) takes at most 3 % longer; a doubtful pair at most 1.5 times as long.
5. Two runs give the same bits.

No limit is moved until a case gets through. If a rule is not met, it is named and the code is left so
that nothing gets worse.
