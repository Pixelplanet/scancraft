# Align All: equal-evidence contradictions and contested inheritance

Date: 2026-12-25. Branch: `agent/j-20261225-122011-75ca` (base `agent/integ-1224`). The code
change is confined to `crates/scancraft-align`; the app side belongs to the other worker.

## 1. Equal-evidence broken cycles

### Cause

In `solve_graph` (`src/graph.rs`), a Good, confirmed pair rejected as `Cycle` was checked against
the tree path between its passes. The old loop skipped every path edge whose evidence was greater
than or equal to the rejected pair's evidence. When all edges in the broken cycle had equal
evidence, every edge was skipped and no pass became contested. A wrong placement could therefore
remain shown as Good.

The review's concrete rows are `dome_1002` ref 2 pass 3 at 179.96 deg / 85.30 mm, `dome_1005`
ref 3 pass 1 at 180.00 deg / 81.75 mm, `dome_1008` ref 2 pass 1 at 180.00 deg / 84.35 mm, and
`dome_feat_1043` ref 2 passes 1 and 4 at 180.00 deg / 82.02 mm and 81.52 mm. Their cycle edges
are `(Good, BothDirections, clear, overlap)`, evidence `(1, 2, 1, 1)`.

Sibling check: `GraphEdge::evidence()` has only two readers in this crate, `priority()` for tree
ordering and this blame loop. There is no second blame or skip site to change. The app's display
of the flag is outside this job.

### Fix

The loop now collects path edges strictly weaker than the rejected pair. If any exist, only those
are blamed, which is the old intended behavior and avoids the innocent costs of a naive `<=`.
If none exists, every path edge with equal evidence is blamed. Thus, with several equal edges,
nobody's guess about which one is wrong is encoded: every pass hanging on any of them is
contested. A pass on a branch through none of those edges keeps its verdict. The rule only sets
`contested` flags after the tree and poses have been built; it never moves or unplaces a pass.

### Test and failed-before evidence

`an_equal_evidence_contradiction_marks_every_pass_hanging_on_the_path` in
`tests/wall_thickness.rs` builds five passes and five hand-made edges. All cycle edges have
evidence `(1, 2, 1, 1)`. The tree places pass 2 through the wrong pair 1->2, pass 1 through 0->1,
and pass 4 below pass 2; pass 3 is on an off-path branch. The test checks the rejected edge, the
parents, the unchanged wrong pose, contested passes 1, 2 and 4, and uncontested passes 0 and 3.
It also checks that passes 1 and 3 remain right.

Failed before with pristine `graph.rs` and the new test file in the pristine worktree:

```text
cd /home/agent/workspace/scancraft-before
export CARGO_INCREMENTAL=0 CARGO_TARGET_DIR=/home/agent/workspace/scancraft-target-before
cargo test --release -j 4 -p scancraft-align --test wall_thickness -- an_equal_evidence a_pass_contradicted --skip discovery --nocapture

thread 'an_equal_evidence_contradiction_marks_every_pass_hanging_on_the_path' panicked at crates/scancraft-align/tests/wall_thickness.rs:548:5:
the wrong pass: another pair of scans says it lies elsewhere
test a_pass_contradicted_by_a_good_confirmed_pair_is_contested ... ok
test an_equal_evidence_contradiction_marks_every_pass_hanging_on_the_path ... FAILED
test result: FAILED. 1 passed; 1 failed; 0 ignored; 0 measured; 17 filtered out; finished in 0.09s
EXIT: 101
```

After the fix, including the two neighbouring hand-built tests:

```text
cd /home/agent/workspace/repo
export CARGO_INCREMENTAL=0 CARGO_TARGET_DIR=/home/agent/workspace/scancraft-target-main
cargo test --release -j 4 -p scancraft-align --test wall_thickness -- an_equal_evidence a_pass_contradicted a_pair_confirmed a_pass_placed --skip discovery --nocapture

test a_pass_placed_through_a_pair_that_was_not_good_is_a_guess ... ok
test a_pair_confirmed_in_both_directions_places_before_one_confirmed_by_the_reverse_fit_only ... ok
test a_pass_contradicted_by_a_good_confirmed_pair_is_contested ... ok
test an_equal_evidence_contradiction_marks_every_pass_hanging_on_the_path ... ok
test result: ok. 4 passed; 0 failed; 0 ignored; 0 measured; 15 filtered out; finished in 0.12s
EXIT: 0
```

The neighbouring tests matter. `a_pair_confirmed_...` covers a rejected pair weaker than the
path, where nothing may be contested. `a_pass_contradicted_...` has an equal edge and a strictly
weaker edge on the path, and only the weaker edge may be blamed. Both still pass.

## 2. Inheritance of the contested doubt

### Cause and fix

The inheritance line `stack.extend(children[p].iter().copied())` had no direct test. The existing
`a_pass_contradicted_by_a_good_confirmed_pair_is_contested` now has a fifth pass, pass 4, placed
through the Good pair 2->4 below contested pass 2. It asserts `result.is_contested(4)`. No
production code was needed for this point; the test pins the existing inheritance.

### Test and failed-before evidence

With only that inheritance line commented out:

```text
cd /home/agent/workspace/repo
export CARGO_INCREMENTAL=0 CARGO_TARGET_DIR=/home/agent/workspace/scancraft-target-main
cargo test --release -j 4 -p scancraft-align --test wall_thickness -- an_equal_evidence a_pass_contradicted --skip discovery --nocapture

thread 'a_pass_contradicted_by_a_good_confirmed_pair_is_contested' panicked at crates/scancraft-align/tests/wall_thickness.rs:467:5:
a pass hanging on the contested one is contested too
thread 'an_equal_evidence_contradiction_marks_every_pass_hanging_on_the_path' panicked at crates/scancraft-align/tests/wall_thickness.rs:550:5:
pass 4 hangs on the contested pass 2
test result: FAILED. 0 passed; 2 failed; 0 ignored; 0 measured; 17 filtered out; finished in 0.06s
EXIT: 101
```

The line was restored immediately. The restored focused run is the 4-passed, exit-0 run above;
the two inheritance assertions pass. The temporary comment-out is not in the committed code.

## 3. Measurements

The before side is base `5c2b4513` in `/home/agent/workspace/scancraft-before`, with pristine
production sources and only the measurement files added; the after side is this branch. Both use
the same `examples/align_all_scenes.rs` harness. Truth classes are
`right` at rotation <= 0.5 deg and RMS <= 1.2 mm, `wrong` at rotation > 2 deg or RMS > 3 mm, and
`mid` otherwise. `Good` is the harness's replica of the app's shown verdict from `pass_qualities`
plus ambiguous, contested, uncertain and wall-guess signals. It omits the app's weak re-fit flag.

The review's own scene generator is not present in the repository or sandbox. Therefore the
numbers below are from the job's generator on the crate's `synthetic` module, not a claim that the
review's exact five flip rows were reproduced. The job generator uses seeds 1002, 1005, 1008 and
1043, with the fourth scene named `feat_1043` by the harness. It has 3 passes for the first three
scenes and 4 for the fourth, so its pass indices are not the review's indices.

### Finding-named scenes, all references

There are 30 non-reference rows per side. The before and after poses, classes and shown verdicts
are identical. Eight `feat_1043` rows gain only a `contested` flag; all eight were already not
Good because of the wall-guess rule.

| class | before Good | before not Good | after Good | after not Good |
| --- | ---: | ---: | ---: | ---: |
| right | 8 | 16 | 8 | 16 |
| wrong | 0 | 0 | 0 | 0 |
| not placed | 0 | 0 | 0 | 0 |
| mid (extra class) | 2 | 4 | 2 | 4 |

For the inside-reference subset, both sides have right/Good 0, right/not-Good 8, wrong/Good 0,
wrong/not-Good 0, not-placed 0, plus mid/Good 2 and mid/not-Good 2. For all other references,
both sides have right/Good 8, right/not-Good 8, wrong/Good 0, wrong/not-Good 0, not-placed 0,
plus mid/not-Good 2. No right placement loses its Good, and no wrong-and-Good placement is
caught in this generator. The hand-built test, rather than these scene rows, is the direct proof
of the equal-evidence fault and fix.

### Further 24-scene sample

The final sample uses seeds 1101 through 1124, six scenes in each of the four families, reference
0, and a deterministic maximum of 1000 points per pass. It has 72 non-reference rows, 18 per
family. Both sides exited 0. An earlier 3000-point inside-reference attempt was stopped before it
produced output because one probe took 89 s; it is not included in these numbers.

| class | before Good | before not Good | after Good | after not Good |
| --- | ---: | ---: | ---: | ---: |
| right | 9 | 18 | 9 | 18 |
| wrong | 0 | 15 | 0 | 15 |
| not placed | 0 | 27 | 0 | 27 |
| mid (extra class) | 0 | 3 | 0 | 3 |

Every scene/reference/pass key has the same rotation, RMS, class and shown verdict on both sides.
Three rows gain only a `contested` flag: `plate_1123` ref 0 passes 1, 2 and 3. They were already
not Good through `ambiguous` and, for passes 1 and 2, `wall-guess`, so no shown verdict changes.
No right placement loses its Good, and no wrong-and-Good placement is caught in this sample. The
18 right/not-Good rows are present before the fix too; they are not new costs.

### Real test sets

The sets were fetched with `tools/testdata/fetch.sh revo-shell-v1 revo-scraper-v1`. The logs contain
real marker and pose output, not skipped-test placeholders. Before runs all exited 0:

| test | before result | after result |
| --- | --- | --- |
| `real_data` | `test result: ok. 7 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1842.24s`, exit 0 | `test result: ok. 7 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 2696.32s`, exit 0 |
| `real_data_flip` | `test result: ok. 4 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1376.89s`, exit 0 | `test result: ok. 4 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 2041.67s`, exit 0 |
| `real_data_scraper` | `test result: ok. 5 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 3003.41s`, exit 0 | `test result: ok. 5 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 2848.53s`, exit 0 |

`real_data` has identical measurement lines before and after, removing only build and wall clock
fields. `real_data_flip` has identical measurement-row multisets and identical TALLY lines
before and after, including `0 wrong but Good` in every tally. All 84 `real_data_scraper` table
lines, including its 30 Align All rows, are also identical as a multiset after removing only their
elapsed-seconds cells. No right placement loses its Good in any of the three real sets, and no real
row changes its shown verdict.

## 4. Test commands and module runs

The focused commands and their result lines are in sections 1 and 2. The library run was:

```text
cargo test --release -j 4 -p scancraft-align --lib -- --skip discovery
test result: ok. 123 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 811.64s
LIB EXIT: 0
```

The full `wall_thickness` test binary also passed:

```text
cargo test --release -j 4 -p scancraft-align --test wall_thickness -- --skip discovery
test result: ok. 19 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 2236.41s
WT EXIT: 0
```

The real-data commands used the following form, with the stated data variable and
`-- --include-ignored --nocapture --skip discovery`:

```text
SCANCRAFT_ALIGN_DATA=$HOME/scancraft-testdata/revo-shell-v1/list.txt cargo test --release -j 4 -p scancraft-align --test real_data -- --include-ignored --nocapture --skip discovery
SCANCRAFT_ALIGN_DATA=$HOME/scancraft-testdata/revo-scraper-v1/list.txt cargo test --release -j 4 -p scancraft-align --test real_data_flip -- --include-ignored --nocapture --skip discovery
SCANCRAFT_SCRAPER_DATA=$HOME/scancraft-testdata/revo-scraper-v1/list.txt cargo test --release -j 4 -p scancraft-align --test real_data_scraper -- --include-ignored --nocapture --skip discovery
```

The scene harness commands were:

```text
# Finding-named scenes, default seeds and all references
/home/agent/workspace/scancraft-target-before/release/examples/align_all_scenes --jobs 2
/home/agent/workspace/scancraft-target-main/release/examples/align_all_scenes --jobs 2

# Further sample, seeds 1101..1124, four families in turn
/home/agent/workspace/scancraft-target-before/release/examples/align_all_scenes --sample 24 --references first --thin 1000 --jobs 2
/home/agent/workspace/scancraft-target-main/release/examples/align_all_scenes --sample 24 --references first --thin 1000 --jobs 2
```

The finding-named harness runs both printed `finding exit: 0`. The final sample logs end in
`SAMPLE EXIT: 0` on both sides. The before and after exit files record `real_data exit: 0`, `real_data_flip exit: 0`
and `real_data_scraper exit: 0` for all three real sets.

## 5. What is still open

- The exact review generator and its five 180-degree rows are unavailable here. Re-running those
  exact scenes remains open; the committed hand-built regression test proves the graph fault
  independently of that generator.
- The harness is a library-signal replica, not a click-through of the app; the app's weak re-fit
  flag is not included. The other worker owns that display side.
- The available scene measurements show no new right-Good cost, but they do not reproduce the
  review's wrong-and-Good rows. The cost-benefit conclusion is therefore limited to the measured
  sets plus the direct hand-built regression, not a claim about the unavailable generator.
- No scanner or installer was used. No app file, `AGENTS.md`, or `docs/open-issues.md` was edited.
