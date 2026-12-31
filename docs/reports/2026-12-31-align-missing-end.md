# Align: the right place when a turned-over part misses one end

Date: 2026-12-31. Branch: `agent/j-20261231-105926-d2be`, from `6de4ef1c` (`agent/next-0103`).
Crate: `crates/scancraft-align`.

## Checklist

- [x] Rules copied and committed before the first number
- [ ] Cause checked
- [x] Nine cases of 2.10 identified, twelve new cases made (fixed seed), measured before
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

## The cases

`cargo run --release -p scancraft-align --example align_honest -- nine` and `-- ends`.

- **The nine.** The sweep on the 480 unseen cases (`work` and `held` 240-479) at `6de4ef1c` has exactly
  nine wrong-and-Good passes: `work` 261, 341, 362, 381, 461, 470 (pass 2), `held` 332, 360, 393. All are
  half turns. All are drains, boxes, trays or a plate, told apart from the half turn only by a hole or a
  small raised mark, and eight of the nine have no table or a table only beside the part.
- **The twelve** (`examples/align_honest/missing_end.rs`, seed 20261231): elongated parts with different
  ends, turned over, one end missing in one scan, the last four nearly symmetric. A first version had plain
  flat faces. Seven of those outlines are mirrored about the long axis, so the part was exactly the same
  turned over and no placement was the right one. Before any change to the search, both faces got marks of
  their own (two bosses on top, one recess underneath). These marks are small, about 5 % of a face.
