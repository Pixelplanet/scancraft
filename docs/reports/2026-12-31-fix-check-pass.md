# Check Pass repairs (2026-12-31)

Branch `agent/j-20261231-140607-646a`, on `agent/next-0103` (`6de4ef1c`). Built from a repair plan written by
reading the code. Everything here was checked on constructed cases and the simulator. **No recording and no
scanner was used.**

## Checklist

- [x] Extraction: the decision part of `evidence.rs::choose` is now `decide()`, with a test that freezes its
  turntable results for a pass with a full return (`dbe2d9af`).
- [x] Turntable judge: a stretch the proposal does not move no longer refuses the repair of another one
  (`3805375a`). A pair whose two ends keep their places to each other (0.3 mm, `TELLS_MM`) is left out of the
  far, span and seam votes. An untouched stretch is taken. A touched stretch still needs evidence.
- [x] Handheld judge: pictures that cannot see a move no longer refuse it; a session boundary no longer cuts
  one correction in two, also on a turntable (`4ca33421`).
- [x] The drift check runs when the pictures refuse every large handheld move (`00c70ac9`).
- [x] A turntable pass without a return keeps a correction the pictures prove (`479195c8`).
- [x] "It fits best where it was stored" is only said when something was compared (`76f08ba0`).
- [x] Drift check: frames between two pictures keep their side of a jump; frames no picture confirms are
  counted and named (`e0c52f47`).
- [x] Drift check: a drift that is too large is reported as such (`e15a18b2`).
- [x] Card texts say what happened to refused moves and noise-sized ones (`7fc459e1`).
- [x] closure-3: a picture of a discarded frame is not paired with its neighbour (`14dfcf60`).
- [x] closure-4: a frame without a log row gets no made-up frame number (`f66eaf51`).
- [x] "Left out now": the four findings below are recorded with their reasons in `docs/open-issues.md` 4.21.
  The tick is for recording them. **None of the four is fixed**, as the plan asked:
  - judge-4, coverage in long passes: **left out**. The fix would accept HC1's run 792 to 819, which failed only
    on coverage and made 798 to 800 worse.
  - judge-5, votes above 300 pictures: **left out**. It changes which pairs vote on measured passes; rare, and
    only a gain is lost.
  - refine-core-2, a good main frame condemned on few points: **left out**. A real fault, but the fix changes
    which frames are set aside on measured passes and weakens the guard against half-turned runs.
  - refine-core-3, carrying a correction to discarded frames: **left out**. It changes the exported poses of
    discarded frames; rare, and Undo helps.

## Tests that fail without the fix

| Block | Tests (each seen failing before its change) |
|---|---|
| Turntable judge | the slip tests in `evidence.rs`; `check_repairs_the_turned_last_quarter_of_a_turntable_pass` |
| Handheld judge | `a_short_slip_the_pictures_cannot_see_keeps_its_repair`, `pairs_inside_a_rigid_block_do_not_outvote_the_pairs_across_its_seam`, and the two session-boundary tests |
| Drift check after a refusal | `the_drift_check_follows_when_the_pictures_refuse_every_large_move` |
| No return | `a_turntable_pass_without_a_return_keeps_a_proven_correction`, `a_refusal_by_the_pictures_names_the_pictures`, `check_repairs_the_turned_last_quarter_of_a_short_turntable_pass` |
| Nothing to compare | `a_side_with_no_other_place_to_compare_is_not_found_good` |
| Jumps | `a_jump_between_two_pictures_goes_to_the_frames_on_its_side`, `a_slip_inside_a_long_stretch_without_pictures_is_placed_or_told` |
| Too far | `twelve_degrees_of_drift_are_reported_as_too_far_and_left_alone` (`after_pass.rs`) |
| Texts | the depth-noise assertion in `a_fault_free_small_far_pass_is_left_as_stored` |
| closure-3, closure-4 | `a_picture_of_a_discarded_frame_is_not_paired_with_its_neighbour`, `a_frame_without_a_log_row_borrows_its_place_in_time_and_no_number` |

## Why the measured turntable passes should not change

The plan's argument, for its own steps:

- Step 1 (handheld judge) only adds joins between turntable stretches. Every measured turntable choice was all-shape
  or all-drift. Joins cannot alter an all-true result, and an all-false one stays all-false.
- Step 3 (no return) acts only with fewer than 3 distant pairs. There the old code always declined. The new code asks
  `guard()`, which declines when a shape warning is set. `2026-12-31-check-order.md` says all 24 seeded
  turntable runs had a warning.
- Step 5 (jumps) changes poses only where a new counter (`jump_gaps`) is above 0.
- Steps 4, 6 and 7 change words only. Step 8 acts only on passes with discarded frames or missing log rows.

**This argument does not cover the turntable judge change**, which was added to the plan later. It can change
single stretches: with the silent pairs gone, a stretch may have fewer than the 3 votes it needs, or a
different share of them. If every touched stretch is refused, the whole result is refused as before. The
frozen test is a constructed case. It is no proof for C3, XC or XCs.

## Decided differently from the plan

- Turntable seam vote: it leaves out only pairs whose end inside the stretch does not move, not every silent
  pair. The stricter rule left the inner stretches of an existing split case without seam evidence.
- "Untouched" also looks at six points spread around each frame's centre, at twice the tolerance. A turn
  about an axis through the centre leaves the centre where it is.
- A stretch with no kept frame is passed over when stretches are joined: the link goes to the next one that
  has frames.
- The simulator test of the turntable repair needs 640 frames (shorter passes had too few picture pairs for
  the judge), which takes longer than the capture helper's 120 s, so it has its own 600 s helper. A second,
  250-frame test came with the no-return step.
- The app test for "drift check after a refusal" was dropped: on the simulator the shape result on a smooth
  handheld scene varied too much for a stable test. The decision has a unit test.
- "Too far" is said only when the angle limit is exceeded. A pass rejected on millimetres alone says what it
  said before. The test adds -8° to a scene that already drifts about 4° the other way.
- The first commit has the right author but the committer name of the sandbox.

## Existing tests changed

- `one_turn_needs_local_seam_evidence_and_no_distorted_stretch`: its correction moved nothing (one rigid turn
  about the origin with every centroid at the origin), so under the new rule every stretch was untouched. It
  now has a centroid and corrections that differ from frame to frame. With poses equal to the stored ones it
  now expects every stretch taken. The split case keeps its old assertions.
- `large_handheld_move_needs_coverage_even_with_good_pairs_at_one_end`: the corrections now differ per frame,
  as the plan asked (one rigid block is now covered by a pair anywhere in it). It also asserts that the frame
  stays where it was stored.
- `a_turned_side_is_set_aside_only_where_the_pass_itself_condemns_it`: the 90° case no longer claims the stored
  place fits best (planned).
- `colour_return_explains_a_short_pass_without_changing_it`: new wording.
- `after_pass.rs`: one `match` got the new `TooFar` arm, needed to compile.
- `a_fault_free_small_far_pass_is_left_as_stored`: one assertion added.

No limit was moved in an existing rule. New limits: 0.3 mm for "tells nothing" and 1 mm for a step between two
frames (`STEP_MM`).

## Not measured (to do on recordings)

1. C3, XC, XCs, all eight seeds: poses and discard flags against `2027-01-03-shape-judge.md`, and C3 stays
   refused where it was refused. `jump_gaps` must be 0; where it is not, compare median, 95 % and largest
   increase before accepting the jump change.
2. C2, C60: no return, must stay as they are.
3. HC1: 832 keeps its move; 796 and 798 to 800 no worse than live. If 792 to 819 is now taken, withdraw the
   wider coverage rule first.
4. HC1, HC2, HF1, HF2: which runs are kept for lack of votes, and what the drift check now does after a
   refusal.
5. A continued turntable pass and a continued handheld pass: none was ever measured.
6. A pass with a real jump, and one with a blank side.
7. Good passes with gaps: how often the green line becomes "only partly checked".

## Verification

Release builds on Linux (for faster rebuilds the test binaries were built with LTO off and 16 codegen units).

- `scancraft-refine`, all tests with `--skip discovery`: 48 + 47 passed.
- `scancraft-pipeline`, `after_pass`: 11 passed, 1 failed, 9 ignored. The failure is the known red
  `handheld_printed_table_corrects_is_deterministic_preserves_surface_and_cancels_fast`.
- App, all 68 tests matching `check_pass`, each in its own process: all passed.
- App, `track_again`: 76 passed, 4 ignored.
- `cargo check --release --workspace --exclude scancraft-splat --tests --examples`: passes. Its warnings are in
  files this work did not touch.

**Memory.** Running the `check_pass` tests together with 3 threads was killed for lack of memory on a 13 GB machine
without swap (13.8 GB in one process). The two `colour_step_on_a_tracked_again_pass_*` tests need 5.8 GB each and
run side by side. The base commit needs the same (5.73 and 5.78 GB), so this is older than this work. The new
640-frame turntable test adds 3.3 GB for about 2.5 minutes, which makes it more likely. On a machine of this size
run the module with `--test-threads 1` or 2.

## After the review

An independent review found two places where the new judge applies a move the old one refused. Both held.

1. **Turntable part turn, wrong shape move applied (medium).** Without a return, the veto took the median over all
   near pairs. Pairs inside a block that moved as one read the same before and after and outvoted the pairs across
   its seam. Now only pairs that tell something can refuse. Where a run of moved stretches has fewer than 3 such
   pairs, nothing changed in the decision (the correction is kept), but the card now says "The colour pictures
   could not check the whole correction. Compare New and Before before you use it." Keeping it was chosen over
   declining: the user can still reject it, and declining would throw away a correct repair with no way to get it.
   **So a wrong move that no picture sees is still offered**, now with that warning. The 250-frame simulator
   repair is such a case and shows the warning; the 640-frame one does not.
2. **Handheld, one or two pictures against a move ignored (low).** They now refuse it when every one of them is
   more than 1.2 times as far apart and by more than 0.1 mm (the two limits already in use), judged on the
   placement that is really left after other refusals.

Tests in `evidence.rs`, all four seen failing before the fix: `pairs_that_cannot_see_a_move_do_not_outvote_those_across_its_seam`,
`a_turntable_move_the_pictures_cannot_check_is_kept_and_said`,
`one_or_two_pictures_that_contradict_a_handheld_move_refuse_it`,
`one_picture_judges_the_placement_that_is_really_left`. No existing test changed. All 72 app tests matching
`check_pass` pass (release, LTO off, one thread). Passes with a full return take the same code path as before
(their frozen test is unchanged). No recording, scanner or window.

Still open, from the same review: a handheld move that **no** pair sees is applied without a word on the card.
