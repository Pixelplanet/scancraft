# Align: the right place when a turned-over part misses one end

Date: 2026-12-31. Branch: `agent/j-20261231-105926-d2be`, from `6de4ef1c` (`agent/next-0103`).
Crate: `crates/scancraft-align`.

## Answer

- **The reason given in 2.10 is right in part.** A half turn about what both passes share leaves the part
  half the missing length off, and a turn about the middle of the whole pass, moved along the part, is the
  right placement. **Finding it is not enough:** the right placement covers about half as much as the
  wrong one, and the existing judgement picks the wrong one.
- **Built:** turned placements moved along the part (`symmetry::turned_and_moved`). Of the nine cases the
  right placement was proposed in 5 before and is in 8 now; it comes out first in 1.
- **It is off by default** (`RobustConfig::moved_turns`). Switched on, parts that are nearly symmetric lose
  their Good on right results, some right placements become wrong, one real scan gets a wrong Good, and
  Align gets slower. With the switch off the results are those of `6de4ef1c`, so the app behaves as
  before.
- **Rule 1 is not met** (1 of 9, 0 of 12). For the turned-over parts the missing end is not the cause at all.

## Checklist

- [x] Rules copied and committed before the first number
- [x] Cause checked
- [x] Nine cases of 2.10 identified, twelve new cases made (fixed seed), measured before
- [x] Search built
- [x] Rule 1 measured
- [x] Rule 2 measured
- [x] Rule 3 measured
- [x] Rule 4 measured
- [x] Rule 5 measured
- [x] `scancraft-align` tests pass
- [x] `docs/open-issues.md` 2.10 up to date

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
  small raised mark.
- **The twelve** (`examples/align_honest/missing_end.rs`, seed 20261231): elongated parts with different
  ends, turned over, one end missing in one scan, the last four nearly symmetric. A first version had plain
  flat faces. Seven of those outlines are mirrored about the long axis, so the part was exactly the same
  turned over and no placement was the right one. Before any change to the search, both faces got marks of
  their own (two bosses on top, one recess underneath). These marks are small, about 5 % of a face.

## 1. The cause

Measured on `6de4ef1c`, with the placements within 2 degrees and 1 mm of the truth counted as right.

- **One end missing in one pass** (`held` 332). The moving pass is whole. Half round about its own middle
  is the right placement within 0.1 mm. Align turned it about the middle of the overlap, which lies half
  the missing length away. The slide search after it compares face heights only; over a flat face they
  agree all along the missing length, so it does not stop at the right place.
- **Opposite ends missing** (`work` 341, 362). Both passes are about equally long, so no outline says how
  far to move. Only a hole or a mark both passes saw tells, and here the cut runs through it.
- **Not proposed was not the only fault.** In 5 of the 9 the right placement was among the candidates
  already (`work` 261, 381, 461, 470 and `held` 393).
- **It is proposed and still loses.** Score is mostly overlap. With opposite ends missing the right
  placement overlaps about 45 %, the half turn 80 to 95 %, and what speaks against the half turn is one
  hole over solid surface. The judgement weighs openings only for two faces of a wall.
- **`held` 393** has the right placement at 1.89 times the score of the chosen one. A placement through a
  wall (9 % overlap, outlines contradicting on 217 mm²) is promoted over it by the through-opening
  comparison (`better_through_wall` / `better_shared_openings`).
- **Turned over (the twelve).** The right placement is proposed in all twelve, before any change, and
  loses to the **fold**: the face one pass saw laid onto the face the other saw. A control run of the same
  twelve with **no end cut off** is wrong in 10 of 12 too. The missing end is not the cause here. The two
  faces differ only by small marks (a design choice of these cases, see above), and the fold overlaps
  about twice as much as the walls the passes really share.

## 2. What was built

`symmetry::turned_and_moved`, used by `align_robust` when `RobustConfig::moved_turns` is set:

- **When.** Not for a best result that is Good, found from both directions, overlaps both passes by 90 %
  and agrees with them in fine detail. And only when the outlines say an end may be missing: their lengths
  differ by more than 3 mm, or a pass stops without an end wall.
- **Turns.** Half turns about the surface normal and the two outline axes, all about the middle of the
  moving pass, and the turned-over starts. The axes come from the side walls: after a cut a box is about
  square, and the spread of its points was 10 degrees off.
- **Shifts.** Along either axis: the ends of the two outlines brought together, and the best agreements of
  the **inner** walls (holes, steps, marks). The end walls outweigh a hole by far and lead to the wrong
  turn. Table points are left out.
- **Bounded:** 3 turns about the middle and at most 6 + 6 shifted starts.
- Named `SpinSlide` / `Flip` like the other alternatives, so the app needs no change for the new results.


## 3. Results per case

"Proposed" is the best score of a right placement over the best result's (in the pair alignment), "-"
when there is none. "After" is with `moved_turns` on; with it off every row is as before.

### The nine

| Case | Part | Before | Proposed | After | Proposed |
| --- | --- | --- | --- | --- | --- |
| `work` 261 | drain, 3 scans | wrong, Good | 0.75 | wrong, ambiguous | 0.75 |
| `work` 341 | drain | wrong, Good | - | wrong, Good | 0.50 |
| `work` 362 | box | wrong, Good | - | wrong, ambiguous | 0.46 |
| `work` 381 | drain, 3 scans | wrong, Good | 0.49 | wrong, Good | 0.49 |
| `work` 461 | drain | wrong, Good | 0.47 | wrong, Good | 0.47 |
| `work` 470 (pass 2) | tray, 3 scans | wrong, Good | 1.00 | **right**, ambiguous | 1.00 |
| `held` 332 | box | wrong, Good | - | wrong, ambiguous | 0.99 |
| `held` 360 | tray | wrong, Good | - | wrong, Good | - |
| `held` 393 | plate | wrong, Good | 1.89 | wrong, ambiguous | 1.89 |

Wrong and Good: 9 before, 4 after. Right and first: 0 before, 1 after.

`held` 360: not even the fine fit holds the right place. Started at the truth, it slides 17, 7 and
2.5 mm away on the 2, 1 and 0.5 mm grids, so a start near the right placement would not stay there.

### The twelve turned over

Every one is wrong before and after, with the right placement proposed both times.

| Case | Missing | Before | Right / best score | After | Right / best score |
| --- | --- | --- | --- | --- | --- |
| round-end | 24 % | wrong, ambiguous | 0.66 | wrong, ambiguous | 0.66 |
| notch-and-hole | 25 % | wrong, ambiguous | 0.50 | wrong, ambiguous | 0.50 |
| taper | 20 % | wrong, Good | 0.55 | wrong, Good | 0.55 |
| tongue | 21 % | wrong, ambiguous | 0.75 | wrong, ambiguous | 0.75 |
| fork | 15 % | wrong, ambiguous | 0.66 | wrong, ambiguous | 0.66 |
| side-lug | 12 % | wrong, ambiguous | 0.64 | wrong, ambiguous | 0.64 |
| chamfer | 19 % | wrong, Good | 0.61 | wrong, Good | 0.61 |
| two-holes | 33 % | wrong, ambiguous | 0.59 | wrong, ambiguous | 0.47 |
| one-hole (nearly symmetric) | 21 % | wrong, ambiguous | 0.72 | wrong, ambiguous | 0.72 |
| off-centre-hole (nearly symmetric) | 19 % | wrong, ambiguous | 0.61 | wrong, ambiguous | 0.61 |
| two-radii (nearly symmetric) | 26 % | wrong, ambiguous | 0.94 | wrong, ambiguous | 0.94 |
| corner-notch (nearly symmetric) | 27 % | wrong, Good | 0.57 | wrong, ambiguous | 0.57 |

## 4. The rules

1. **Not met.** Right placement first: 1 of 9 (needed 7) and 0 of 12 (needed 9). Before: 0 and 0.
2. **Met** with the switch off (the default): all 17 ignored `real_data*` tests pass with real run times,
   limits unchanged, and their logs are the same as on `6de4ef1c` apart from the times. With the switch on
   they pass too, but see section 5 for what their limits do not catch.
3. **Met with the switch off:** nothing new runs, the nine and the twelve give the same poses to the bit,
   and all 640 results of the sweep equal those of `6de4ef1c` (everything but the run time). **Not met with it on**, see section 5.
4. **Met with the switch off.** **Not met with it on**, see section 6.
5. **Met.** The nine and the twelve, each run twice with the switch on under load: the same bits.

## 5. What switching it on costs

The sweep of `examples/align_honest` on the 480 cases of 2.10 (ids 240-479 of both series), 640 results (pairs, and both placed passes of the
three-scan cases). "Right" here is the report tool's 1 degree and 1.5 mm.

| Results | Off (as `6de4ef1c`) | On |
| --- | --- | --- |
| right and Good | 102 | 82 |
| right, not Good | 325 | 338 |
| wrong, Good | 9 | 4 |
| wrong, not Good | 171 | 184 |
| not placed | 33 | 32 |

- No wrong placement gains a Good in the sweep, and 5 of 9 lose theirs.
- **18 right and Good results lose their Good** and 2 are no longer placed. A tray, a drain or a box
  with a half turn that fits almost as well is now asked about. On the plain tray the rival is a
  placement that is equally true.
- **8 right placements become wrong** (none of them was Good).
- **Real scraper scans with the table left in** (`align_all_with_each_reference`, runs `auto all`):
  before, Align All placed nothing. With the switch on it places scan 2 against scan 1 (and 1 against 2)
  **178 degrees and 87 mm wrong and calls it Good**. The test has no limit on these runs and stays green.
  This alone rules out switching it on. The isolated part (`part all`, `part+sor all`) keeps its errors
  and verdicts.
- Synthetic catalogue (`align_all_scenes`, `align_consistency`, `synth_align --truth-isolation`,
  `synth_near_ties --check`): the same placements and verdicts with the switch on and off.
  `tools/eval/run.sh` runs `synth_eval --no-align` and does not reach this search.

## 6. Times

One machine with 6 cores, idle, `examples/align_honest`; total seconds of each set against the same
code as `6de4ef1c`. Single runs, so read them to about 8 %.

| Set | Off / before | On / off, three runs |
| --- | --- | --- |
| 32 ordinary pairs (right and Good at once) | 0.95, 0.92 | 1.16, 1.10, 1.08 |
| the nine | 0.97, 0.98 | 1.24, 1.24, 1.04 |
| the twelve | 0.98, 0.98 | 1.18, 1.10, 1.01 |

- Off: no extra work; the spread is the machine.
- On: ordinary pairs take 8 to 16 % longer (rule: 3 %). Not every Good pair counts as "covering the part"
  (90 % overlap of both passes, agreement in fine detail, found from both directions), so many of them
  still get the moved turns. Doubtful pairs stay within 1.5 times in total; the slowest single one was 1.53.
- The first run of the "on / off" column is from an earlier build against `6de4ef1c`.
- Dense real scans were not timed on an idle machine with the switch on.

## 7. Checks

- `cargo test --release -p scancraft-align`: 232 passed, 0 failed, 31 ignored.
- All ignored `real_data*` tests with `revo-shell-v1` and `revo-scraper-v1`: 17 passed, switch off and on.
- `cargo clippy -p scancraft-align --all-targets`: no warning on a new line.
- New tests: two unit tests in `symmetry.rs`, one in `tests/align_honest.rs`.
- Not built: the app and the other crates. The only change to the public interface is one new field of
  `RobustConfig`; the app starts from `RobustConfig::default()`.
- No scanner, no window.

## 8. What stays open

- **The judgement, not the search, is now the limit.** Score grows with overlap, so a placement that
  lays more surface on surface wins over the right one on a part with a missing end. Openings (a hole
  over solid surface) are counted against a placement only between two faces of a wall. Counting them
  there for one face too, and weighing outline contradictions against overlap, is the next thing to try.
- **`held` 393** needs no new search: the right placement scores 1.89 times the chosen one and is
  pushed down by the through-opening comparison.
- **Turned-over parts fold** face onto face (10 of 12 even with no end missing). This is its own fault
  and has nothing to do with missing ends.
- Trying the switch on where it can only add a doubt (keep the old best, take the moved turns only as
  rivals) would keep right placements right, but would still cost Good on the sweep. Not tried.
- **The app is unchanged.** To switch it on: `config.moved_turns = true` in
  `apps/scancraft/src/app_project.rs::robust_config`. Not advised as it stands.
