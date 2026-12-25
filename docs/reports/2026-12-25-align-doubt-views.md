# Align All doubts in the app: the views say the same as the verdict

2026-12-25, branch `agent/j-20261225-122014-0b1c` (base `agent/integ-1224`). App side only
(`apps/scancraft`); the library rule in `crates/scancraft-align/src/graph.rs` is another worker's.
Review: `docs/reports/2026-12-25-align-contested.md`. Rule for all points: a doubt the app has
shown goes away only when something new measured it away or the user places the pass anew, never
by Accept, Save, Reopen, Make Reference, Refine, or a fit that ends where it began.

Method per point: test first, seen failing on the unfixed logic, then the fix, then the test
passing. The fail-first run used the same new tests with the old logic kept behind the helpers
(`doubt_line`, `pair_colour`) and the old code paths, so every failure below is the old behaviour,
not a broken test.

## Point 2: `align_all_doubt` dropped `weak_wall`, and `contested`/`uncertain_pair` overrode `alternative`

**Cause.** `app_project.rs::align_all_doubt` returned early for `rests_on_contested(p)` and
`rests_on_through_uncertain(p)` with `weak_wall: false` hardcoded, so a pass placed through an
unsettled wall by an unsure pair lost the wall guess: `guessed_walls` no longer listed it, and a
later Align Pass / Point Pairs resting only on that pass missed `rests_on_guess` and could show
Good. Separately, `project.rs::label_as`/`headline_as` and `ui_panels.rs::doubt_tip` checked
`contested` and `uncertain_pair` ahead of `alternative`, so a contested pass switched to its rival
kept reading "another pair says it lies elsewhere" although the user had moved it.

**Fix.**
- `align_all_doubt`: both early returns now sit under `if !alternative` and set
  `weak_wall: o.rests_on_wall_guess(p)`. A pass the user moved off its measured pose is an
  alternative placement whatever the measured pose was doubted for; the rival walk below returns
  `alternative: true` for it.
- `label_as`/`headline_as`: `self.alternative` is checked first.
- `doubt_tip`: the alternative text moved to the top as an early return (same words as before for
  a pure alternative), the shared closing advice became the const `DOUBT_TIP_END`, and the
  `by_hand` branch no longer excludes `alternative` (unreachable combination, simplified).

**Tests** (all failed before, all pass now):
- `align_all_a_pass_placed_through_an_unsettled_wall_and_an_unsure_pair_keeps_both_doubts`:
  pass 2 through `wall(1, 0.98)` with `through_uncertain`, pass 3 hanging on it. Before: pass 2
  got `weak_wall: false` and `guessed_walls(&app, Some(4))` was `[false, false, true]`; the test
  wants `[false, true, true]`.
- `align_all_a_contested_pass_switched_to_its_rival_reads_as_an_alternative_placement`: after
  `switch_align_all_placement(2)` + Accept, pass 2 (and pass 3, which moved with it) reads
  `alternative: true`, `contested: false`, label "alternative placement", verdict Fair, warning
  tone. Before: `contested: true` with the contested label.

## Point 3: the Align All preview card hid `contested`/`uncertain_pair`, and Fair pairs were green

**Cause.** `poses_preview_body` filtered the doubt line with `.filter(|d| d.weak_wall)`, so a
contested or unsurely placed pass showed "Uncertain" with no explanation before Accept. The Pairs
list coloured `EdgeKind::Placed`/`Confirmed` by `e.is_guess()` only, so a measured `Fair` edge
rendered in the green of a clear one.

**Fix.** The filter became the helper `doubt_line(d) = d.weak_wall || d.contested || d.uncertain_pair`
(a plain ambiguity keeps its own line; an alternative reads "placed" and needs none). The pair
colour became `pair_colour(e, t)`: warning when `e.is_guess() || e.verdict != Some(Verdict::Good)`,
green only for a clean Good. Poor and Fair edges are amber, not red: they are measured results
with a named weakness, not errors.

**Tests** (failed before, pass now):
- `the_align_all_card_shows_a_doubt_line_for_a_contested_or_unsurely_placed_pass` (ui_panels):
  `doubt_line` true for weak_wall, contested, uncertain_pair; false for a plain ambiguity.
- `a_measured_pair_that_is_not_good_is_never_green_in_the_pairs_list` (ui_panels): Good clean
  green; Good with a rival, Fair, Poor all warning.

## Point 4: `accept_preview` omitted `d.contested`

**Cause.** The status chain in `accept_preview` had branches for `weak_wall`, `alternative`,
`by_hand`, `uncertain_pair`, then the ambiguity `else`. A `HandResult::Fitted` whose doubt was
`contested` (Move/Turn or Flip "Fit from here" settling back on a contested pass) fell into the
`else` and printed "another placement fits almost as well", a false ambiguity message.

**Fix.** Added `else if d.contested` before the final `else`:
"Aligned {name}; another pair of scans says it lies elsewhere, not a confident result".

**Test** (failed before, passes now):
`accept_preview_of_a_fit_that_stayed_on_a_contested_pass_says_so`: accepts a hand fit carrying a
contested doubt; the status must contain "another pair of scans says it lies elsewhere" and not
"another placement fits almost as well"; the stored doubt and the Fair verdict are unchanged.

## Point 5: status wording and `verdict_of`

**Cause and what held.**
- The "it"/"them" count was reported as omitting contested/uncertain. On this branch it already
  includes them (came in with `fb14593b`, in HEAD): the new test
  `the_status_line_names_contested_passes_with_one_pair_saying_it` passes its count assertions
  on the unfixed logic too. Recorded as already fixed, not changed.
- "says" was conjugated with the pass count ("another pair of scans say Pass 2, Pass 3 lie
  elsewhere"). Real. Fixed in `show_align_all` and `guesses_status`: "another pair" is singular
  however many passes it names; only lies/lie varies.
- `AlignAllOutcome::verdict_of` (`alignment.rs`) downgraded a Good only for `rests_on_wall_guess`,
  so a pass hanging on a contested parent could preview as Good while Accept stored a doubt.
  Real. Fixed: Good becomes Fair when `rests_on_wall_guess(p) || rests_on_contested(p)`.

**Tests**:
- `the_status_line_names_contested_passes_with_one_pair_saying_it`: one contested pass gives
  "another pair of scans says Pass 2 lies elsewhere · check it before Merge"; two contested
  passes give "says Pass 2, Pass 3 lie elsewhere" with "check them". The two-pass "says" assertion
  failed before ("say").
- `align_all_verdict_of_a_pass_hanging_on_a_contested_pass_is_never_good`: parent contested,
  child not; `verdict_of(child)` must be `Some(Fair)`. Failed before: `left: Some(Good)`,
  `right: Some(Fair)`.

## Point 6b: app tests for the new doubts

Ten new tests, listed per point above plus:
- `a_contested_placement_keeps_its_doubt_through_refine_undo_redo_and_reopen`: a contested doubt
  survives Refine All with Accept, Undo, Redo, Save and Reopen byte-exact, and clears when the
  pass is placed anew (Point Pairs fit that is not ambiguous). This one passed before the fix as
  well: the Refine/undo/save wiring already kept the doubt; it pins that behaviour so the point 2
  changes cannot silently drop it.
- Together with a weak wall: point 2's first test (unsettled wall + unsure pair + hanging pass).
- Status text for one and for two passes, `accept_preview`: points 4 and 5.

Mutation check (the "switch the wiring off" requirement): the fail-first run IS the wiring
switched off. With `align_all_doubt`'s old early returns (weak_wall hardcoded false), the old
`label_as` order, the old `doubt_line`/`pair_colour` logic, the old `accept_preview` chain, the
old "say" conjugation and the old `verdict_of`, 9 of the 10 new tests fail (below). The tenth
(the Refine/undo/redo/reopen guard) passes because that wiring was already correct; it guards
against regressions, not against the reviewed faults.

## Point 7: Make Reference and deleting the reference lost warnings

Found while reading, not by the review.

**Cause.** `rebase_project` moved doubt, check and wall to the old reference, but a weakly held
pass (`quality.weak`) lost the mark when it became the reference, because the quality stayed
behind. Deleting the reference promoted another pass whose own doubt, check and wall were dropped
without a word (there is no old reference left to carry them to).

**Fix and the choice made.**
- Part 1 (Make Reference): the new reference's whole quality moves to the old reference when it
  carries a never-Good mark (`q.weak || q.faces.is_some()`), like the check does. The quality is
  the only carrier of the weak hold, and the save file persists it only inside a quality, so
  carrying the flag alone would not survive a save. Trade-off, stated: the old reference's card
  then shows the relation's quality numbers measured from the other side; the alternative (a
  quality-less weak mark) has no save representation.
- Part 2 (delete the reference): chose **the status line names what was dropped**. The app does
  not store which pass a placement was placed through (no parent data), so "the passes placed
  relative to the promoted one inherit the doubt" is not implementable without a format change;
  naming is honest and local. `rebase_project` now returns the list of what found no old
  reference ("the placement warning", "the direction check", "the wall", "the weak hold");
  `delete_pass` appends " · {next} is the reference now · {what} is/are dropped: there is no old
  reference to carry it/them to" and says it with the warning tone. `set_reference` names the same
  when Make Reference is used with no old reference. Undo brings the old state back exactly: the
  deletion is one recorded undo step, and the test compares the restored alignment state field by
  field.

**Tests** (failed before, pass now):
- `make_reference_carries_a_weak_hold_to_the_old_reference`: a weakly held pass made reference
  leaves the old reference with the weak quality, a Fair verdict, and the status naming the move.
  Before: the old reference's quality was None.
- `deleting_the_reference_names_the_warning_the_promoted_pass_loses`: deleting the reference when
  the promoted pass carries a doubt names the drop in the status (warning tone), and Undo
  restores the old state exactly. Before: the status was silent.

## Verification

All commands run with `CARGO_INCREMENTAL=0`, `-j 4`, `--release`, from the repo root.

Builds (each `cargo test --release -j 4 -p scancraft --no-run`):

| Build | Content | Exit |
| --- | --- | --- |
| A | pristine HEAD `5c2b4513` | 0 |
| B | new tests + old logic behind helpers (fail-first binary) | 101 first (one shadowing error in a test helper), 0 after fixing it |
| C | all fixes (the pushed tree) | 0 |

Fail-first run, build B binary, command form
`cargo test --release -j 4 -p scancraft --bin scancraft -- <filter> --skip discovery`:

```
=== FILTER: contested ===
test result: FAILED. 1 passed; 5 failed; 0 ignored; 0 measured; 978 filtered out; finished in 0.13s
=== FILTER: unsure_pair ===
test result: FAILED. 0 passed; 1 failed; 0 ignored; 0 measured; 983 filtered out; finished in 0.00s
=== FILTER: doubt_line ===
test result: FAILED. 0 passed; 1 failed; 0 ignored; 0 measured; 983 filtered out; finished in 0.00s
=== FILTER: pairs_list ===
test result: FAILED. 0 passed; 1 failed; 0 ignored; 0 measured; 983 filtered out; finished in 0.00s
=== FILTER: weak_hold ===
test result: FAILED. 1 passed; 1 failed; 0 ignored; 0 measured; 982 filtered out; finished in 0.83s
=== FILTER: promoted_pass ===
test result: FAILED. 0 passed; 1 failed; 0 ignored; 0 measured; 983 filtered out; finished in 0.02s
```

One captured assertion, typical of the rest:

```
thread 'app::tests::align_all_verdict_of_a_pass_hanging_on_a_contested_pass_is_never_good' panicked at apps/scancraft/src/app.rs:12724:9:
assertion `left == right` failed: the preview must not show Good where Accept stores a doubt
  left: Some(Good)
 right: Some(Fair)
```

Same filters after the fixes, build C binary (all exit 0):

```
=== FILTER: contested ===
test result: ok. 6 passed; 0 failed; 0 ignored; 0 measured; 978 filtered out; finished in 0.19s
=== FILTER: unsure_pair ===
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 983 filtered out; finished in 0.00s
=== FILTER: doubt_line ===
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 983 filtered out; finished in 0.00s
=== FILTER: pairs_list ===
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 983 filtered out; finished in 0.00s
=== FILTER: weak_hold ===
test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 982 filtered out; finished in 0.98s
=== FILTER: promoted_pass ===
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 983 filtered out; finished in 0.02s
```

Full app suite on the pushed tree, exactly as the brief specifies:

```
export CARGO_INCREMENTAL=0 && cargo test --release -j 4 -p scancraft -- --skip discovery
```

```
running 982 tests
test result: ok. 946 passed; 0 failed; 36 ignored; 0 measured; 2 filtered out; finished in 705.77s
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.72s
```

Exit code 0. The second result line is the `tests/e2e_pipeline_test.rs` target; the 2 filtered out
are the discovery tests the brief says to skip. No FAILED and no `failures:` anywhere in the
output. Run started 12:21 UTC, finished 12:39 UTC on the tree that was then committed unchanged
(the commit split was verified byte-identical against this tree, see the job's result.md).

## Still open

- The project-open path (`app_project.rs`, "a project without a reference gets the first pass")
  calls `rebase_project` and still drops a carried warning silently (`let _ = ...`, with a comment
  saying so). Make Reference and Delete Pass name it; this path does not yet. One-line follow-up.
- `accept_preview`'s status chain checks `weak_wall` before `contested`, while the card headline
  checks `contested` first; a doubt carrying both flags names different things in the two places.
  Followed the review's proposal literally (contested added before the final else); flagging the
  ordering as an open question rather than reordering on my own.
- Point 3 colours Poor/Fair measured edges amber (`t.warning`), not red: they are measured
  results with a named weakness. If the review wanted red for Poor, that is a one-line change in
  `pair_colour`.
- `doubt_tip`'s alternative early return now also precedes the wall Open/Unread/NotAsGiven early
  returns; only the combination {alternative, weak_wall with an unread wall} changes text, and
  that combination is not produced anywhere today.
- Point 7 part 1 trade-off above (the old reference shows the relation's quality numbers from the
  other side).
- No window was opened; all checks are headless tests. No scanner, no installer, per the brief.

## For docs/open-issues.md (not edited here, another worker's file)

- Align All doubts in the app views: points 2-5 and 7 of the 2026-12-25 align-contested review
  fixed on `agent/j-20261225-122014-0b1c` (this report). Open follow-ups: the silent project-open
  rebase path, the accept_preview/card flag ordering question, and the point 7 quality trade-off.

---

## Run 2 addendum: the faces mark and the delete promotion (second review)

A second independent review of the pre-run-1 state named one more mark lost the same way as
`quality.weak`: `quality.faces` (the faces warning of a hand fit). Checked against the run-1 fix
on 2026-12-25. The branch first merged `origin/agent/integ-1224` (the save-dialog name-field
fixes); one conflict in `ui_panels.rs` (both sides appended tests at the same spot), resolved
keeping both.

**Faces mark: already covered, tests were missing.** The run-1 fix moves the quality when
`q.weak || q.faces.is_some()` in all four places (`rebase_project`'s move condition, its quality
filter, its dropped list, `set_reference`'s carried check), and the save format persists faces
(`faces_differ_mm` / `faces_unseen` in `project.rs`). Added the missing tests:
- `make_reference_carries_a_faces_warning_to_the_old_reference`: the mark moves, verdict Fair,
  dot amber, tip words, `guesses_status`, status wording, Undo/Redo, Save and Reopen.
- `make_reference_carries_a_weak_hold_to_the_old_reference` extended with the same view
  assertions and Save and Reopen.
Both pass on the run-1 code as well: they pin behavior the fix already had, they are not
fail-first tests.

**Delete promotion: the review's proposal adopted; the run-1 choice did not hold the rule.**
Run 1 always promoted the first placed pass and said its marks "are dropped". Two faults: when a
clean placed pass exists the loss is avoidable, and "dropped" says the warning is gone although
the uncertainty does not go away when a marked pass becomes the frame, it attaches to the frame
(every pass placed relative to it stands on that frame). Now `delete_pass` prefers a placed pass
that carries no warning; when every placed pass carries one, the status says which warning the
new frame rests on ("the new frame rests on its ..."), with the warning tone. Undo still restores
the old state exactly.

**Status wording names the actual marks.** New helpers `warning_items` / `join_words`: "placement
warning", "direction check", "wall", "weak hold", "faces warning". Run 1 said "the weak hold"
even for a faces-only mark, and "the placement warning moves" even when only a mark moved. Make
Reference now says e.g. "the faces warning moves to Scan 1".

**Tests** (all in `app.rs`): the two Make Reference tests above, plus
- `deleting_the_reference_promotes_a_pass_that_carries_no_warning`: a clean placed pass is
  promoted, the weak mark survives on the other pass (verdict, dot, `guesses_status`), Undo/Redo,
  Save and Reopen;
- `deleting_the_reference_says_which_warning_the_new_frame_rests_on`: the unavoidable case with a
  doubt and a faces warning, the wording, Undo, Save and Reopen;
- `deleting_the_reference_names_a_weak_hold_the_new_frame_rests_on`: the unavoidable weak
  wording, Undo, Save and Reopen.
The three delete tests fail on the run-1 code by construction (promotion order and wording);
verified by code reading, not by an executed revert (a revert-and-rebuild cycle costs about 20
minutes). The pre-existing `make_reference_and_deleting_the_reference_keep_an_orientation` and
`deleting_the_reference_closes_a_preview_computed_against_it` still pass.

**Verification (run 2).** Build `cargo test --release -j 4 -p scancraft --no-run`: exit 0.
Filtered run `cargo test --release -j 4 -p scancraft --bin scancraft -- make_reference_carries
deleting_the_reference --skip discovery`: `test result: ok. 7 passed; 0 failed; 0 ignored; 0
measured; 987 filtered out`, exit 0 (5 new/updated + 2 pre-existing). Full suite: see below.

```
running 992 tests
test result: ok. 956 passed; 0 failed; 36 ignored; 0 measured; 2 filtered out; finished in 632.67s
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.53s
```

Exit code 0, no FAILED anywhere (the second line is the `tests/e2e_pipeline_test.rs` target; the
2 filtered out are the discovery tests). Run 13:11 to 13:26 UTC on the tree that was then
committed unchanged.

**Still open.** The project-open rebase path still does not name a carried warning (its comment
says so). Make Reference moves the whole quality including its numbers; the review allows
dropping the numbers, but the marks live only inside a quality and the save file persists them
only inside one, so a numbers-less quality would show nonsense on the card.

**Follow-up (2026-12-25, agent pool `agent/j-20261225-164818-9f3a`).** The project-open path is fixed: as Delete Pass does, it now prefers a placed pass that carries no warning (`warning_items`), and when every placed pass carries one, `rebase_project`'s dropped list goes into the open notice — the status says "… is the reference now · the new frame rests on its …" with the warning tone instead of dropping the marks silently. Test `opening_a_project_without_a_reference_keeps_a_carried_warning` (clean-pass-preferred and all-marked cases, with save and reopen) failed without the fix and passes with it.
