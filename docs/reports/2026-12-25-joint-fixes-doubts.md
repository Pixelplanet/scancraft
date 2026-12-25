# Joint review fixes: the doubts of placed passes (2026-12-25)

Branch `agent/j-20261225-090940-774b` (base `agent/integ-1224`). This report covers the findings
about placed-pass doubts; another worker fixed the closing / saving / capturing findings of the
same review on the same base.

The rule applied throughout: **a doubt the app has shown goes away only when something new was
measured that settles it, or when the user places the pass anew — never by Accept, Save, Reopen,
Make Reference, Refine, or a fit that ends where it began.** The decision lives in
`AlignState::verdict` / `AlignState::doubt`; the dot, the card, the rows and the status line ask it.

## Finding 2 (HIGH): contradicted (`Poor`) or unconfirmed (`Fair`) placements flipped to `Good` after Accept and Reopen

**Cause.** `AlignState::verdict` (`apps/scancraft/src/project.rs`) read the direction check only
for `AlignMethod::ByHand`, so an accepted Auto / Point Pairs placement whose check contradicted it
(or did not confirm it) judged by its quality alone and read Good. `align_colour` /
`align_dot_tip` (`ui_panels.rs`) looked only at `doubt`, `q.weak` and `q.faces`, so the dot stayed
green on a Poor hand placement, and the card hid the contradiction line unless the method was
ByHand / Point Pairs. `accept_preview` said "All passes are aligned: Refine All, then Merge" in
the success colour.

**Fix.**
- `AlignState::verdict` asks `alignment::checked_verdict` for every method (contradicted → Poor,
  unconfirmed or ambiguous → at most Fair), then caps at Fair when the placement is in doubt. A
  check kept without a quality (Make Reference moves it, see below) still shows what it measured.
- `align_colour` / `align_dot_tip` ask `state.verdict()`: Poor → error colour, Fair → warning.
- The card shows the contradiction line for every method (the `by_hand` gate and its
  `debug_assert` are gone).
- `accept_preview` builds the state first, reads its verdict, and its success arms now require
  `Good` and an empty `guesses_status()`; otherwise the status line warns with what
  `guesses_status` names (new lists: placements the other pass contradicts, placements aligning
  the other way round did not confirm) or with the overlap's own words.
- `guesses_status` names contradicted and unconfirmed placements (only passes with no doubt of
  their own), and its it/them count now includes the contested, uncertain, contradicted and
  unconfirmed lists (they were missing).
- Refine All keeps the direction check it did not re-measure (`accept_poses` Refine arm), and
  `refined_verdict` builds the would-be state and asks its verdict, so the Refine preview shows
  what Accept will store.

**Test.** `app::tests::a_contradicted_or_unconfirmed_placement_never_flips_to_good_on_accept_or_reopen`
(Auto + contradicted → Poor, Point Pairs + contradicted → Poor, Auto + unconfirmed → Fair, each
through `show_preview` → `accept_preview` → save → reopen; plus a ByHand contradicted placement
for the dot and its tip). Seen failing before the fix ("the verdict flips on Accept"), passing
after. Commit `fb14593b`.

## Finding 5 (HIGH): Move / Turn with Fit from here dropped `q.weak` at the same pose

**Cause.** `fit_from` re-measures the quality at one pose and `evaluate` never sets `weak` (only
Align All's re-fit does), so a fit that ended where a weakly held pass was returned a fresh
quality without the flag; `doubt_that_stays` carried doubts but not the weak hold, and the pass
read Good, green, without moving.

**Fix.** `show_hand_result` (`app_place.rs`) keeps `quality.weak` on the preview and its first
placement when the fit stayed within the same-pose limits (`fit_stayed`, shared with
`doubt_that_stays`) and the placement the card started from was weakly held (`weak_that_stays`:
the pass's own quality, or the proposal's it was opened on), and the message says "it is where it
was, so it stays weakly held". This matches what Refine All already did.

**Test.** `app::place_ops::tests::a_fit_that_ends_where_it_began_keeps_the_weak_hold` (real fit
through `open_tool` / `run_tool` on a pass placed weakly by Align All; the fit ends 0.0° / 0.0 mm
from where it started). Seen failing before the fix ("the fit dropped the weak hold at the same
pose"), passing after; all `place_ops` tests pass. Commit `f3e5215a`.

## Finding 3 (HIGH): deleting the Reference while a preview is open left zero Reference passes

**Cause.** `delete_pass` cleared `align_preview` only when the preview's own pass was deleted,
not when the deleted pass was placed (and therefore part of the frame or model the preview was
computed against). The promotion then made the preview's pass the Reference and Accept overwrote
it with `Aligned`.

**Fix.** `delete_pass` computes `was_placed` before the retain and clears the preview when
`a.pass == id || was_placed` (after `end_hand`, which can restore a held preview). `accept_preview`
refuses, with a warning that names the pass, when the preview's pass is the Reference now, and
drops the stale proposal.

**Test.** `app::tests::deleting_the_reference_closes_a_preview_computed_against_it`: preview open
on pass 2, delete reference pass 1 (plain, and with a Move / Turn card holding the preview), then
Accept — the reference survives; plus a preview whose pass became the Reference in the meantime
is refused. Seen failing before the fix, passing after. Commit `86bd0524`.

## Medium: Make Reference silently cleared a pass's placement doubt (and its check and wall)

**Cause.** `AlignState::Reference` is a unit variant and `rebase_project` overwrote the whole
state, so the doubt, direction check and wall record of the new reference vanished; after Save
they were gone for good.

**Fix.** The reference is the frame, so its own placement fields have no meaning there — but they
belong to the *relation*, and the old reference is now the pass placed through that relation.
`rebase_project` therefore moves the new reference's `doubt`, `check` and `wall` to the old
reference (the wall with `fraction` and `reverse_fraction` swapped: the two faces swap sides),
which becomes `Aligned { method: Auto, quality: None, .. }`. The quality stays behind: it was
measured for the new reference's pose and would misstate the old reference's. Passes that hung on
either pass keep their own fields (nothing moves geometrically), unplaced passes are untouched,
and `set_reference` says where the warning went ("the placement warning moves to …", warning
colour). Undo/redo restore the exact prior state (one snapshot, as before).

Checked for a chain of three (the pass hanging on the new reference keeps its own doubt) and for
unplaced passes (untouched). Deleting the reference pass promotes another pass through the same
`rebase_project`, but there is no old reference left then, so nothing moves — that path is
unchanged (open question, below).

**Tests.** `make_reference_moves_the_placement_warning_to_the_old_reference` (doubt moves, chain
of three, unplaced pass, undo/redo exact, save + reopen keeps it) and
`make_reference_moves_the_check_and_the_wall_to_the_old_reference` (contradicted check → the old
reference shows Poor; wall record moves with the faces swapped). The tail of
`point_pairs_a_clear_align_pass_result_and_make_reference_decide_a_doubtful_placement_and_refine_keeps_it`
encoded the old rule ("the old reference is placed with nothing in doubt") and now asserts the
moved doubt instead. Commit `d242830c`.

## Low: Align Pass while a Track Again result waits left a stale preview that Accept applied to the new points

**Cause.** `align_auto_with` / `align_point_pairs` guarded with `align_blocked`, which knows
nothing about a waiting Track Again result; `replace_with_tracked` did not clear an open
`align_preview`; `accept_preview` returned silently when editing was blocked.

**Fix.** Both align paths refuse while `track_again_waits()` and say why ("Replace, keep or
reject the new result first"); `replace_with_tracked` clears the previews and the pair picking
(a preview computed from the old points would be applied to the new ones); `accept_preview` says
why it refused. Deviation from the review's proposal: the guard is `track_again_waits()`, not
`proposal_blocks()`, because `wall_field.rs::place_wall_again` (`WallOf::Proposal`) legitimately
re-runs `align_auto_with` with an open preview to apply a given wall thickness — blocking on any
open proposal would break that.

**Test.** `track_again_tests::align_pass_refuses_while_a_track_again_result_waits_and_replace_closes_a_stale_preview`
(real captured passes, a real Track Again run left waiting): Align Pass refuses without starting
a job (seen failing before the fix: "Align Pass started behind the waiting result:
Some(\"Aligning Pass 1\")"); a preview opened over the waiting result is closed by Replace.
Commit `1b943f04`. The comment corrections are commit `8311725d`.

## Comments corrected (same rule)

- `PlacementDoubt::uncertain_pair` and `alignment.rs::through_uncertain` said "or the pass hangs
  on one that was"; the library counts only the pass's own pair for `uncertain`
  (`crates/scancraft-align/src/graph.rs`), so the comments now say that. (`contested` really is
  inherited down the tree; its comments were right.)
- The `PlacementDoubt` doc listed Make Reference among the ways a doubt is decided; it now says
  Make Reference moves the doubt to the old reference.

## What was not checked

- No window / GUI run: all proofs are through the app's own methods in tests (the review's
  findings were script- and test-reachable; the window paths already guard most of them).
- No scanner, no real recordings: the Track Again test uses the simulator.
- Deleting the reference pass promotes the next placed pass through `rebase_project` with no old
  reference left, so that pass's own doubt/check/wall are dropped there (as before this change).
  Whether they should move to a pass that hung on the deleted one is open.
- A check moved by Make Reference is pose-bound on save like every pass field: it is written with
  the old reference's pose, which is where the relation now stands.
- The full app suite was run after finding 2 (898 passed, 0 failed) and again at the end with all
  fixes in: **903 passed, 0 failed, 36 ignored** (`cargo test --release -j 4 -p scancraft -- --skip
  discovery`). No library crate was changed, so no library suites were run. The `place_ops` module
  (59 tests) and the `track_again_tests` module (41 passed, 3 ignored) were also run on their own
  after their findings.
