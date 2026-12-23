# Placing a pass by hand: Flip, Move / Turn, Two Sides (2026-12-22)

Branch `agent/manual-align` on `1a3dc3b`. Library `crates/scancraft-align/src/manual.rs`, app
`apps/scancraft/src/app_place.rs`, measuring example
`crates/scancraft-synth/examples/synth_manual_place.rs`. No scanner used, no window opened.

**Result:** Move / Turn and Two Sides meet their targets. Flip works, but **its target is not
claimed**: only 2 passes of the fixed list counted as holdable when the list was fixed (5 were
needed). Of all 7 passes, 4 end on the truth.

Two reviews followed. Sections 2 to 9 describe the state after their fixes; section 10 lists the
findings. Section 11 (later the same day) tries Flip on real scans and changes when a flip reads Good.
Section 12 (2026-12-23) is a third review: it changes when a flip, a noisy scan and Two Sides read Good.
Where sections 2 to 11 say something else about Good, section 12 counts.

## 1. What was built

Three tools on the Align stage (ribbon group **By Hand**, a pass's context menu):

- **Flip** turns the pass half way round about the long, middle or short axis of its own box.
- **Move / Turn** moves and turns it by numbers or arrow keys. The keys follow the view: right on
  the screen is right. Page Up / Page Down take the third axis, Shift makes ten times the step.
- **Two Sides** places it as the other side of a wall whose thickness the user types ("about
  3 mm", or from - to).

The pass is shown where the card puts it while the numbers change. That live preview cannot be
accepted. **Apply** fits the surfaces from there and shows an ordinary proposal with Accept /
Reject and one undo step. With **Fit from here** off, the pass stays exactly where it was put.

- A fit that slides back to the old placement, goes too far, or ends elsewhere where the scans match
  worse than at the hand placement is dropped, and the message says so.
- When another placement fits as well, the proposal is **ambiguous**, never Good, and Next Placement
  shows the other one.
- A placement that no fit confirmed is a guess, never Good: "Placed by hand · check it in the
  view", also after saving and reopening and after Refine All.
- The reference pass is refused with the reason. An unaligned pass starts with the middle of its box
  on the middle of the model's.
- Opened on an open proposal, a tool starts at the placement shown; Cancel brings the proposal back.

Script steps: `tool:flip|moveturn|twosides`, `flipaxis:`, `handfit:`, `moveby:`, `turnby:`,
`wallonto:`, `wallmm:`, `wallrange:`, `reject`.

## 2. Flip

**Fixed list:** every pass Align Pass puts more than 150° off, in the default mode of `synth_align
--truth` on the base commit. "Holdable" was marked before tuning: started from the exact truth,
`refine_fine` or the first version of `fit_from` stays within 1° / 1.5 mm.
"Matching flip" is the one of the three whose pose is nearest the truth in rotation. Errors are
degrees / mm.

| Scene, pass 2 | Holdable | Align Pass | After the flip | After the fit | Verdict | Fit, s |
| --- | --- | --- | --- | --- | --- | --- |
| box_edges | yes | 180.0 / 61.9 | 88.5 / 52.3 | **90.0 / 52.9** | ambiguous (wrong) | 4.8 |
| flat_vents | yes | 180.0 / 64.9 | 44.0 / 38.9 | 0.05 / 0.13 | Poor | 5.6 |
| heldout_faces_a | no | 180.0 / 68.1 | 51.6 / 39.3 | **51.6 / 40.1** | Poor | 6.9 |
| heldout_faces_b | no | 180.0 / 46.6 | 28.8 / 28.9 | 0.17 / 0.21 | Uncertain | 7.5 |
| plate_screws_bosses_ribs | no | 180.0 / 68.4 | 44.3 / 34.2 | 0.08 / 0.15 | Good | 9.4 |
| shell_three_pass | no | 177.2 / 72.9 | 3.1 / 40.5 | 0.15 / 0.15 | Uncertain | 11.6 |
| align_no_overlap | see below | 180.0 / 107.8 | 72.6 / 95.9 | **kept by hand** | guess | 2.6 |

`align_no_overlap` passes the rule only on paper: the two passes share no surface, so
`refine_fine` has nothing to move and returns the truth it was given; `fit_from` finds nothing.

Rates: 4 of 7 passes; 1 of the 2 that were marked holdable. The final `fit_from` holds 6 of the 7
from the exact truth, so by that later measure it is 4 of 6. That is still under 80 %.

**Why three miss:**

- **box_edges:** no pass axis near the needed one (44° off). Align Pass left the box with its long
  side across the other one's. After the flip it is a quarter turn off, and the surfaces fit there
  as well. The proposal says "another placement fits better", and Next Placement shows the right one
  (0.05° / 0.28 mm).
- **heldout_faces_a:** no pass axis near the needed one (26° off), and clutter left by the
  isolation. 69 % of what is taken for pass 1's object is table, so its edges cannot be lined up.
- **align_no_overlap:** nothing to hold on to (above), and no axis near (36° off).

**Clutter is what these passes have in common.** In six of the seven, 9 to 29 % of the points taken
for the object are table or blocks beside it. Two steps deal with that: loose pieces that stand on
the pass's table are left out of the box and the fit, and for a flat pass the fit also starts with
the long edges lined up. They took the rate from 0 to 4 of 7. With the exact object instead
(`--truth-isolation`, run before the review fixes) Align Pass itself is right on all of the list but
two: box_edges, where Flip then ends at 0.03° / 0.08 mm, and align_no_overlap. So **cleaning the pass
first helps more than flipping it**, and the Flip card says so.

**The wrong axis can still look right.** Of the 14 flips about an axis that is not the matching one,
one is shown as Good without a warning: plate_screws_bosses_ribs, short axis, 43 mm off. (Sections 11
and 12 add checks for this.)

**More flips** (`folded`): each of the 15 passes was put half a turn wrong about each axis of its
box, fitted there, then flipped back. 38 of 45 end within 1° / 1.5 mm, none is wrong but Good. This
is an easier test, because the wrong placement was made from the truth with the tool's own axis.
Misses: align_no_overlap (3), align_rim_trimmed (3; it slides along its rim from the truth too),
shell_three_pass pass 3 (1, too far).

## 3. Move / Turn

Five scenes, fixed order, 10 random starts each of 0-10° and 0-10 mm. Within 0.5° / 1 mm:

| Seed | Result |
| --- | --- |
| 1 | 50 of 50 |
| 2 | 49 of 50 |
| 3 | 50 of 50 |
| 4 (used while fixing) | 50 of 50 |

Scenes used: shell_two_pass 2, shell_three_pass 3, flat_two_pass_offset 2, flat_two_pass_tilt 2,
perforated_grille_same_side 2. The rule is "the first five that hold from the exact truth". The grille
did not hold before the fixes (24.8 mm off) and does now, so it took the place of
flat_vents_same_side 2. The one miss is on the grille, shown as ambiguous. Before the extra starts near
the hand placement were added, the grille alone brought seed 4 down to 42 of 50.

How far off a start may be (exactly this turn and this shift, 50 trials per seed; seeds 5, 71 and 72):

| Start, ° and mm | Right after the limits | Wrong but Good, of 50 | Right but not shown as Good, of 50 |
| --- | --- | --- | --- |
| 2 | 100 % | 0 | 20 |
| 5 | 98 to 100 % | 0 | 19 to 20 |
| 10 | 92 to 98 % | 0 | 16 to 19 |
| 15 | 82 to 86 % | 0 | 11 to 13 |
| 20 | 30 to 42 % | 2 to 7 | 5 to 7 |
| 30 | 0 % | 0 | 0 |

A pass put within about 10° and 10 mm fits. From 20° on a flat part can settle one feature further
along and still look Good, so the result has to be looked at. In the first version, one seed also had a
wrong Good at 10 and nine at 15. The price: right fits on the grille and the tilted plate are often
Poor or Uncertain.

**Real scans** (S2 onto S3 of the Revo shell, 12 random starts of up to 10° and 10 mm, judged by
Revo's markers): 12 of 12 within 0.5° / 1 mm, mean 0.14 mm, all Good.

## 4. Two Sides

| Sheet, thickness typed | V fold | Dome |
| --- | --- | --- |
| 2 mm | 0.003° / 0.06 mm | 0.007° / 0.04 mm |
| 3.7 mm | 0.002° / 0.13 mm | 0.035° / 0.20 mm |
| 6 mm | 0.001° / 0.10 mm | 0.027° / 0.12 mm |

All Good, solid, without a thickness warning (limits 0.1° / 0.35 mm), 7-14 s each.

- **6.5 mm typed for a 2 mm wall:** V fold and dome come out as a guess, with "not the thickness you
  gave" or the better thickness. The pose found is the right one in both cases.
- **Two unrelated parts:** nothing is offered.
- **Real shell scans, S2 onto S1, 3.0 mm typed:** the same pose as Align Pass in the same run, about four
  times faster.

| | From the verified transform | From Revo's markers (S2 to S3 to S1) | Wall | Time |
| --- | --- | --- | --- | --- |
| Align Pass | 1.088° / 2.506 mm | 0.136° / 0.568 mm | 2.84 mm | 86 s |
| Two Sides | 1.088° / 2.506 mm | 0.136° / 0.568 mm | 2.84 mm | 21 s |

The two references are themselves 1.15° / 2.41 mm apart; the markers are the better one.

The word for the Two Sides placement was Good when this was measured. The change of section 11 turned it into
a guess, which that section did not say; since section 12 it is Good again.

## 5. Limits and what they rest on

| Limit | Value | Measurement |
| --- | --- | --- |
| Move / Turn, fit may move the pass | 20° / 25 mm | starts of 10° and 10 mm fit back in 92 to 98 %; from 20° on wrong fits look Good |
| Flip, fit may move the pass | 20° / 60 mm | the middle of the box is only a guess at the point of the turn: 40.5 mm was needed on shell_three_pass |
| Flip, flat pass, turn in its plane | 60° | 29 to 52° were needed on four plates; 90° stays out because a nearly square plate also fits a quarter turn off |
| Wall, one thickness typed | ± 0.8 mm | the search needs two starts that agree |

The two Flip limits were chosen on the fixed list itself, so its rate is not an independent test.

**Times** (PC in heavy use by others): Flip fit 3-19 s, Move / Turn 2.3-3.3 s (1.5 s in a quieter
moment, 0.7 s before the extra starts), real S2 onto S3 5-8 s, pass axes under 0.35 s. Live
preview of a 680 000 point pass: 66 ms with every point (slowest 95), 12.5 ms thinned to about
136 000 points while the numbers change (slowest 17); all points come back after 0.2 s at rest.

## 6. The automatic search is unchanged

`synth_align --truth` and `--truth --truth-isolation` over all 15 passes, base binary against this
branch: every line is the same apart from the seconds. None of the search modules (`global.rs`,
`graph.rs`, `thin_wall.rs`, `quality.rs`, ...) was changed. (Section 12 did change `quality.rs`,
`refine.rs` and `cloud.rs`: how a nearest point is looked up, not which one is found.)

**Hand-placed passes later:** Refine All refits them and keeps the "by hand" doubt. Align All places
every pass anew and does not start from the hand placement, so it can propose the old wrong
placement again; Reject keeps the hand one. This was read in the code and not run.

## 7. Tests

| Suite | Passed | Failed | Ignored |
| --- | --- | --- | --- |
| `scancraft-align` | 131 (19 new) | 0 | 14 |
| `manual_place`, all with its three ignored tests (all sheets, real S2 to S1, real S2 to S3) | 21 | 0 | - |
| `real_data`, `real_data_trim`, `real_data_wall`, all with their ignored tests on the real scans | 9 | 0 | - |
| `scancraft-synth` | 34 | 0 | 3 |
| `scancraft` (`--skip discovery`) | 722 (24 new) | 0 | 30 |

Limits of older tests are unchanged. Two runs failed only on time limits with the PC loaded by other
builds, and passed when repeated: an app run before the review (18 tests, "the job did not finish in
300 s" and "timed out waiting for frames"), and `a_large_surface_indexes_and_fits_fast` in an align run
after it (a fit of 1 s took 339 s).

Each new test was made to fail by breaking its rule on purpose, except where noted:

| Test | Rule broken |
| --- | --- |
| half turn; nudge | pivot formula; order Z, Y, X |
| square plate axes; blocks beside a plate | box not turned about its normal; loose pieces kept |
| where a fit went (decision) | slid-back check removed; turn in the plane not allowed |
| placement kept | limits ignored |
| rough placement fitted back | ICP results ignored |
| Two Sides dome; wrong thickness | wrong thickness range; no thickness warning |
| draft never accepted | check in Accept removed |
| preview / Reject / Accept / undo | turn numbers ignored; "by hand" doubt removed. It also found a real fault: the card closed one frame late |
| Move / Turn fits; script steps; comma steps | the hand pose returned as the fit; `moveby:` not joined |
| never Good without a fit; contradicted fit | doubt removed; reverse view ignored |
| reference refused; card on a proposal | another pass taken; proposal not kept |
| card does not outlive undo etc.; failed fit | card kept by `clear_previews`; error swallowed |
| arrow keys; cards draw; Two Sides in the app | sign dropped; empty form; weak wall not marked |

**Not shown to fail on their rule:**

- *Folded plate:* its control is that Align Pass is 180° off. With the ICP switched off it still passed,
  because the flip alone is within the limits. It now also asks that the fit halves the distance;
  that addition was not broken on purpose.
- *V fold as two sides:* survived the wrong thickness range (the dome failed).
- *Unrelated parts:* no wall is found at all, so none of the rules I broke is reached.

## 8. To look at on a real screen

- The three cards: layout, wrapping, the note at the end.
- The ribbon at the smallest window with the new By Hand group.
- How smoothly the live preview follows typing, dragging a number and held arrow keys on a large pass.
- Keys: whether the arrow keys also move the focus between fields after a click in the card, and that
  they do nothing to the pass while a number is being typed.

## 9. Open

- **Flip on cluttered passes** (3 of 7 missed). Next step: offer a quarter turn next to the three half
  turns (box_edges).
- **A wrong fit can still look Good** after Move / Turn starts of about 20° / 20 mm. The ambiguity check
  only knows the rivals it tried. (After a flip: none left in what was measured, sections 11 and 12.)
- **A plate with nothing but its edges in common:** two faces of a plain plate (no holes) turned 32° in
  the plane were fitted 32° off with surfaces that read Good, because flat faces pair at any turn. Seen in one
  synthetic trial while writing the tests (not checked for the ambiguity warning); not solved.
- **Clutter without a known table** stays in the fit: only a loose piece that stands on the pass's own
  table is left out.
- **Not done:** nothing was tried in the window. (Flip on `revo-scraper-v1`: done, section 11.)

## 10. Review

Two independent reviews of `1a3dc3b..1a90eec`, one of the library and one of the app. Every finding
was checked first; all of them held. Each fix has a test that fails when the fix is taken out,
except the two lines marked "test only".

**Library** (`manual.rs`; tests in `tests/manual_place.rs`)

| Finding | Severity | Fix | Test |
| --- | --- | --- | --- |
| Real surface left out as clutter: a fifth of S2 (rim and bosses that hang loose in the air) | medium | A loose piece goes only when it stands on the pass's table (3 mm). The message says when 5 % or more was left out | `a_loose_piece_of_the_part_holds_it_and_a_block_on_the_table_does_not`; real scans: `the_real_shell_is_fitted_back_from_a_rough_placement` |
| Clutter judged on the joined model: a small placed pass that touches no other was dropped | medium | Judged per pass, before joining | `a_small_placed_pass_that_touches_no_other_still_holds_the_pass` |
| A right hand placement swapped for a worse scoring one far away | medium | The hand placement is a direct start of the fine fit; a worse result elsewhere is dropped; places within 10 mm where the detail agrees are tried | `a_right_placement_on_repeating_holes_is_not_swapped_for_a_worse_one` |
| A wrong Flip fit shown as Good | medium | Quarter turns and slides are tried; a rival with 70 % of the score makes the result ambiguous | `a_block_a_quarter_turn_off_is_ambiguous`; app: `a_flip_that_ends_a_quarter_turn_off_offers_the_other_placement` |
| Start table from one seed | low | Three seeds, as ranges (section 3) | - |
| Steps of Flip without a test | low | Test only: starts lined up in the plane, the fit that pairs both faces, the two thickness rules | `a_flip_also_undoes_a_turn_in_the_plane_of_a_plate`, `a_thin_part_is_held_by_its_two_faces`, `a_thickness_the_scans_do_not_confirm_is_told` |

**App** (`app_place.rs` unless noted)

| Finding | Severity | Fix | Test |
| --- | --- | --- | --- |
| Apply on an untouched card cleared an "ambiguous" warning | medium | A fit that ends where the pass was (1.5° / 2 mm) keeps the ambiguous, alternative or weak-wall doubt; a "by hand" doubt is cleared | `a_fit_that_moves_nothing_keeps_the_doubt_of_an_ambiguous_placement` |
| Merge possible with a card open, at the old place | medium | Merge waits: "Apply or cancel the open tool first" | `merge_waits_for_an_open_card` |
| Old-project test too weak | low | Test only: the doubt, method and verdict that come back are checked, and the older doubts | `a_project_without_the_by_hand_key_opens_as_before`, `the_doubts_of_an_older_project_open_unchanged` |
| Card could be changed while its fit ran | low | The card is disabled meanwhile | `a_card_cannot_be_changed_while_its_fit_runs` |
| Two Sides card did not say that the thickness differs | low | "A guess: the scans give ... mm, not the thickness you gave" on the card | `two_sides_places_the_other_face_and_a_wrong_thickness_is_a_guess` |
| "Accept or reject" shown for a proposal hidden behind a card | low | Names the open tool instead | `another_pass_waits_for_the_card_not_for_the_proposal_behind_it` |
| Contradicted fit Poor on the card, better after Accept | low | Poor after Accept and after reopening | `a_fit_the_other_pass_contradicts_is_not_good_after_accept` |
| "Measuring the pass" stayed when measuring had failed | low | "The pass could not be measured. ..." | `a_pass_that_cannot_be_measured_says_so` |
| Draft and arrow keys not tested over a proposal, in a field | low | Arrow keys moved into `arrow_keys`; behaviour unchanged | `a_draft_over_a_proposal_is_never_accepted`, `the_arrow_keys_leave_a_field_its_keys` |

A rival can score higher than the placement shown, because the fit goes to the nearest one. It then
reads "fits better", not a percentage over 100 (`a_rival_that_scores_higher_has_no_percentage`).

After the fixes `synth_align` was run again, `--truth` and `--truth --truth-isolation`: every line equals
the base commit's apart from the seconds. The Two Sides numbers of section 4 came out the same.

## 11. Flip on real scans (2026-12-22, evening)

Three Revo Scan scans of one flat ice scraper (public set `revo-scraper-v1`), 133 x 45 x 12 mm.
Test: `crates/scancraft-align/tests/real_data_flip.rs` (ignored; same `SCANCRAFT_ALIGN_DATA` variable
as the other real-data tests). Library only: the test calls the tool with the app's settings, but the
app itself was not opened.

**Result**

- Turned back about the **right axis**, the scraper finds its place: 15 of 18 within 1° / 1.5 mm. The
  other three are one pair and end 1.24° / 0.51 mm off, on the right side.
- Turned about the **wrong axis**, it read **Good although wrong in 8 of 36 cases** (9 of 36 on the denser
  clouds). After the fix below: **0 of 72**.
- The fix has a price: some right flips lose their Good and read Uncertain. 2 of 12 on the denser real
  clouds, 7 of 14 on synthetic scenes.

### The markers are not a reference here

The task was to compare with Revo's markers. That does not work for this set. All stickers are on the
turntable, the table or blocks, and the part was laid down differently each time (front up, back up, on
its long edge). The markers of two scans meet within 0.2 mm, and the part is then 91° (R1 to R3) or 92°
(R2 to R3) off. A test shows this.

The reference is the part itself: R1 and R2 were each fitted to R3 with a separate program that starts
from 216 turns. The outer surfaces lie 0.07 and 0.04 mm (RMS) on each other; the next best placement is
0.44 mm or worse. With the sparser clouds of the same scans it comes out the same within 0.034° /
0.032 mm, and with only one half of the part within 0.05° / 0.05 mm (one half: 0.21° / 0.22 mm). **R1 to R2
is less certain:** one shows the front, the other the back, they share little more than the edges, and
the reference goes through R3.

### How the part was cut out

As a user would: Plane Cut on the table, then on the turntable. In R1 the turntable is not found by itself
the second time, so the test clicks it (Pick Surface). Left as they are, R1 and R3 keep the turntable
(38 to 39 % of the points), and Align Pass then lines up the turntables: R1 to R3 91° wrong, Uncertain. **Clean
the scans before aligning or flipping.** (R2's fused file is not cropped to the part either, although it
was thought to be.)

### What ordinary Align gives

| Pair (both ways) | Align Pass | Word |
| --- | --- | --- |
| R1, R3 | right, 0.02° / 0.02 mm | Uncertain one way, Good the other |
| R2, R3 | right, 0.03° / 0.03 mm | Good |
| R1, R2 | **179° wrong about the long axis**, 25 mm | **Good, no warning** |

The front of the scraper lies on its back. This is very likely the flipped scan the user reported. The
right placement is not among the results Align found. With the denser clouds it is the same, except that
R1 onto R3 reads Good too.

Flip about the long axis from there (cleaned and denser clouds, both ways):

| | After the turn | After the fit | Word |
| --- | --- | --- | --- |
| R1 to R2 | 1.05° / 3.4 mm | 1.37° / 0.74 mm | Uncertain, another placement fits |
| R2 to R1 | 1.91° / 3.5 mm | 0.91° / 0.90 mm | Uncertain, another placement fits |
| R1 to R2, denser | 1.09° / 3.4 mm | 1.36° / 0.64 mm | Uncertain, another placement fits |
| R2 to R1, denser | 1.95° / 3.6 mm | 0.56° / 0.50 mm | Uncertain, another placement fits |

All four are on the right side; two meet the 1° limit. The other two axes end wrong in all eight cases,
never Good; in one of them Next Placement is right, in three it is 1.36° or 1.37° off.

### Every pair, every axis

Each pass was turned half way round from its right place about one axis of its box, then flipped about
each of the three. 6 ordered pairs, 18 flips about the right axis and 36 about a wrong one.

| | Right first | of them Good | Wrong but Good | Next Placement is the right one |
| --- | --- | --- | --- | --- |
| Right axis, before | 15 of 18 | 9 | 0 | 0 |
| Right axis, now | 15 of 18 | 9 | 0 | 0 |
| Wrong axis, before | 0 of 36 | - | **8** | 1 |
| Wrong axis, now | 0 of 36 | - | **0** | 16 |
| Denser clouds, right axis, before / now | 18 / 18 of 18 | **12 / 10** | 0 / 0 | - |
| Denser clouds, wrong axis, before / now | 0 / 0 of 36 | - | **9 / 0** | 1 / 16 |

Two more ways were run on the cleaned clouds: the wrong placement fitted first (as if the user had
accepted it), and the third pass flipped onto the two others together. All 162 flips: **wrong but Good
20 before, 0 now**; right axis 50 of 54 right, 30 of them Good, before and now; for the wrong axis Next
Placement was the right one in 7 of 108 before and is in 58 now.

No flip ended in another place than before (all 216 compared).

All wrong but Good results are the same mistake: one face of the scraper on the other. A right flip can
also carry "another placement fits": 2 of the 15 right ones (4 of 18 with the denser clouds), all
between R1 and R2. That is where the denser clouds lost two Goods: R2 to R1 is right, but the wrong half
turn scores twice as high.

In 10 of the 36 wrong flips (14 with the denser clouds) no fit held. The pass stays where it was turned,
Poor or Uncertain, and the tool does not say that another axis would fit.

### The fault and the fix

1. **The tool never looked at the axes the user did not choose.** Now the half turns about the other two
   are fitted as well. One that scores at least 70 % of the shown placement (the limit that was there
   already) makes it ambiguous and is offered by Next Placement.
2. **Good did not look at the fine detail.** Front on back overlaps by up to 65 % and stays inside the
   1.5 mm limit, but half of the points are more than 0.2 mm apart. Two scans of the same face differ by a
   tenth of that. The tolerance that should notice this grows with the misfit, up to 0.8 mm. Now
   a hand placement whose scans scatter by more than 0.3 mm is never Good (changed for noisy scans in
   section 12). 0.3 mm is three times the
   0.1 mm that `FineMatch` already uses as its smallest tolerance; it was not fitted to these scans.
   Measured: placements that were wrong but Good 0.34 to 0.49 mm; right ones 0.04 to 0.12 mm (R2 with
   R3) and 0.13 to 0.18 mm (R1 with R2). The distance from 0.34 to the limit is small.

Neither changes where a pass ends up. They only take Good away and offer the other placement.

**Success measure, written down before the change, and what came out:**

| Measure | Wanted | Result |
| --- | --- | --- |
| Wrong but Good, wrong axis | 0 of 36 | 0, met |
| Right axis | still 15 right, 9 Good | same, met |
| Denser clouds and synthetic scenes (not used for the rule), wrong but Good | not more | 9 to 0 and 10 to 2, met |
| Synthetic scenes, right first | not fewer | 38 of 45, same, met |
| Denser clouds, right and Good | at most 2 fewer | 12 to 10, just met |
| Synthetic scenes, right and Good | at most 2 fewer | 14 to **7, missed** |
| Fit time | at most doubled | 1.34 times the processor time (848 s to 1137 s for 18 flips of R3 onto R2), met |

**The missed one:** in three scenes (plate_screws_bosses_ribs, shell_two_pass, shell_three_pass) a wrong
half turn scores 0.94 to 3.8 times as much as the right one. Before, both read Good, so Good said
nothing there. Now both carry the warning. The tool cannot tell them apart; the user can, in the view.

**Still wrong but Good:** 2 of 90 on synthetic scenes, both box_edges, a plain box of which the two scans
share the edges. (Section 12: 0 of 90.)

**Not tested here, and wrong:** every flip above starts from a wrong place. A pass that stood **right** and is
flipped by mistake could still read Good, and Two Sides lost its Good. Section 12 has both.

The synthetic numbers are `synth_manual_place <scenes> folded --all` (new: also the two wrong axes). After
the change only the 24 rows that read Good before were run again, plus 4 others, because the change can
only lower Good. All 28 poses came out the same.

**Tests:** `a_flip_about_the_wrong_axis_offers_the_right_one` and
`one_face_laid_on_the_other_is_never_good` (`tests/manual_place.rs`); both fail on the code before. Two
older tests had "a quarter turn off looks Good" as their premise. It no longer does, so they now
only ask that nothing contradicts it: `a_block_a_quarter_turn_off_is_ambiguous` and, in the app,
`a_flip_that_ends_a_quarter_turn_off_offers_the_other_placement`.

Results on the final code: `scancraft-align` 133 passed, 0 failed; the three ignored tests of
`manual_place` (two of them on the real shell scans) pass; the app's placement tests 70 passed, 0 failed.
Not run: the rest of the workspace, and the ignored tests of the other real-data files.

### Open

- **Align Pass itself still says Good to the folded pair.** The same 0.3 mm rule was tried there and
  taken out again: on Align's finer grid the wrong placement scatters by 0.29 to 0.30 mm, right at the
  limit. It needs its own measurement, not a limit moved to fit this part.
- **When no fit holds**, name the axis that would fit.
- **Find Table misses R1's turntable** after the table has been cut away.
- Not checked: the app's window and the messages on the card.

## 12. Third review: when a placement may read Good (2026-12-23)

An independent review of the state of section 11. Six findings, each checked in the code and in the measurements
before anything was changed; all held.

| Finding | Severity | Fix | Test that fails without it |
| --- | --- | --- | --- |
| A pass that stood **right** and is flipped by mistake could read Good: the place it came from was never looked at | high | That place, as it stood and fitted there, is a rival like the other axes (same 70 % rule): "it fitted better where it was". Next Placement leads back | `a_flip_of_a_pass_that_stood_right_is_never_good`; app: `a_flip_of_a_pass_that_stood_right_says_it_fitted_where_it_was`; real scans: `a_flip_of_a_pass_that_stands_right_is_never_good` |
| The same after a flip that is held only through a wall: nothing that faces the same way says which face is which | high | After a flip, fewer than 100 pairs that face the same way, or fewer than pairs through the wall: never Good, "The scans share too little surface to tell the faces apart" | `a_flip_held_only_through_the_wall_is_in_doubt_and_a_move_is_not`, `a_ragged_rim_is_no_doubt_about_a_placement_the_faces_hold` |
| The fixed 0.3 mm limit took Good from right placements of noisy Full-field scans, in Move / Turn too | medium | The limit follows the scans' own noise (below) | `a_noisy_scan_is_judged_by_its_own_noise` |
| Two Sides on the real shell was a guess because of a few hundred pairs along the rim | medium | A placement that is held through the wall is not judged by its rim (Two Sides, Move / Turn; a flip still is) | `a_ragged_rim_is_no_doubt_about_a_placement_the_faces_hold`; real scans: `the_real_shell_is_placed_as_two_sides` now asks for Good |
| The app gave no reason, or a wrong one ("Weakly held", Align All's word), and Accept reported success | medium | A doubt of its own (`Quality::faces`), saved with the project. Card and inspector: "The scans differ by 0.4 mm where they overlap · they may show different faces". Accept warns with the same reason | `a_doubt_over_the_faces_says_why_and_is_measured_again_by_refine_all`, `a_weakly_held_alignment_stays_flagged_across_a_save_and_reopen` |
| Refine All could never clear it | low | It is measured again where Refine All puts the pass; "weakly held" from Align All stays as before | the same app test |
| A flip of a large pass far from the other scan takes many minutes | low | Partly: a nearest point is looked for only as far as it counts. The fine fits themselves still look at any distance | `cloud.rs`, index test; all 135 synthetic poses unchanged |

### The scatter limit now

Each scan's own noise is measured (`own_noise`): how far a point lies from the curved sheet through its
neighbours within about 4 mm. Two scans of one surface may scatter by both noises together, but never less than
0.3 mm (the old limit, so good scans are judged as before) and never more than 0.42 mm.

| Scan | Own noise |
| --- | --- |
| Revo scans of the scraper | 0.01 to 0.03 mm |
| Laser passes of the POP 4 | 0.03 and 0.07 mm |
| Dense Full-field passes of the POP 4 | 0.15 to 0.55 mm |

0.42 mm is the safer side of a trade-off. It was set from the noisiest right pair measured (0.41 mm). Twelve
folded placements of the Full-field passes that a fit held scatter by 0.55 to 1.23 mm. **The price:** in a test with
very noisy synthetic scans (0.6 mm on every point), ribs of 0.6 to 0.8 mm laid on other ribs scatter by 0.41 mm, and Move /
Turn calls that Good. A fold whose relief is no larger than the noise cannot be seen this way. After a flip the
rivals still catch it.

### Numbers

"Before" is the state of section 11, "now" the final code.

| Measurement | Before | Now |
| --- | --- | --- |
| Pass stood right, flipped, all 15 synthetic passes (45 flips), wrong but Good | - | **0** |
| The same, 10 flat scenes with the exact object, wrong but Good: as they are / with 0.1 mm more noise / 0.23 mm / without side walls (30 flips each) | 0 / 1 / 0 / 2 | **0 / 0 / 0 / 0** |
| The same on the synthetic shells (exact object), wrong but Good | at least 1 of 9 | **0 of 9** |
| Pass stood right, real scraper, cleaned / denser clouds (18 flips each) | - | **0 / 0** |
| Synthetic, wrong place, flipped about a wrong axis (section 11's 90), wrong but Good | 2 | **0** |
| Synthetic, right axis: right / right and Good, of 45 | 38 / 7 | 38 / **6** |
| Real scraper, all 162 flips: right axis right / Good, of 54 | 50 / 30 | 50 / 30 |
| Real scraper, all 162 flips: wrong but Good | 0 | 0 |
| Real scraper, wrong axis, the right placement is offered, of 108 | 58, the only one offered | **66**, 54 of them as the first |
| Real scraper, denser clouds, right axis: right / Good, of 18 | 18 / 10 | 18 / **9** |
| Move / Turn, 7 pairs of private Full-field and laser passes from the right place, Good | 2 | **6** |
| Move / Turn, flat scenes with 0.23 mm more noise, right and Good | 0 of 7 | **4 of 7** |
| Two Sides on the real shell | a guess | **Good**, same pose |

- "Before" on the noisy scenes, the scenes without side walls and the 10 flat scenes was worked out from the same
  runs with the old rules, not run with the old program. The "at least 1 of 9" and the 2 of 7 are the
  reviewer's numbers.
- All 135 poses of the synthetic table are the same as before section 11. Only the word and the offers changed.
- The place the pass came from can now be the strongest rival and push the right axis to second place, so
  **Next Placement now steps through all rivals**, not only the strongest.
- **The price:** right flips lose Good where the other place fits as well. Synthetic 7 to 6 (exact object with 0.1 mm more
  noise 5 to 3, without side walls 2 to 0), denser scraper 10 to 9. A right flip that is held only through a wall is
  never Good; compare the faces in the view, or use Two Sides.
- One flip of `shell_three_pass` (59 mm wrong) was still Good with the first version of this fix, because 102 pairs
  along the rim passed the 100-pair rule. That is why pairs through the wall now count against it.
- Time for the 162 flips of the scraper: 1526 s before, 1382 s now, both with three threads and the PC in use by
  others. The large shell flip that took the reviewer 2499 s was not run again.

### Tests

| Suite | Passed | Failed | Ignored |
| --- | --- | --- | --- |
| `scancraft-align` | 137 (4 new) | 0 | 18 (1 new) |
| `scancraft-io` | 81 | 0 | 1 |
| `scancraft-synth` | 34 | 0 | 3 |
| `scancraft` (`--skip discovery`) | 723 (2 new) | 0 | 30 |
| `manual_place`, its three ignored tests (two on the real shell scans) | 3 | 0 | - |
| `real_data_flip`, its four ignored tests (one new) | 4 | 0 | - |

In the full app run one older test failed, `a_flip_that_ends_a_quarter_turn_off_offers_the_other_placement`: it
asked for exactly two placements, and now every rival is offered (six there). It was changed to accept that, still asks
that the first rival is the right one, and passed when the placement tests were run again (26 of 26). The app
tests were not run a third time as a whole. Not run: the driver crate, the rest of the workspace, and the ignored
tests of `real_data`, `real_data_trim` and `real_data_wall`.

Twelve rules were taken out one at a time (the place it came from, the own noise, its upper limit, the rim, the
two rules after a flip, the scatter rule, and in the app the card line, the warning on Accept, the measuring in Refine
All, the words and the saving): each time the test named above failed.

`synth_align --truth`, with and without `--truth-isolation`, on all 15 passes: apart from the seconds and the
new field in the printout every line is the same as before these tools, so the automatic search is unchanged.

### Open

- **Move / Turn can still call a drifted fit Good** on a flat perforated plate whose hole walls were removed
  (`right perforated_grille_same_side --no-sides`): 1.6° / 4.7 mm off from the exact truth, no rival, scatter
  0.05 mm. Not new, and not one of the findings.
- **A fold hidden in noise** (above), in Move / Turn only.
- **Flips of large passes are still slow.** Next: drop starts that touch almost nothing before the fine fits, and
  give their nearest-point search a limit too (it is shared with live tracking, so it was left alone).
- The open points of section 11 stand. The window was not opened: the new lines on the card, the inspector and
  the tooltips were only read back from the drawn text in tests.

Repeat with `synth_manual_place <scenes> mistaken | right | folded --all`, options `--noise`, `--no-sides`,
`--truth-isolation`, `--detail`.
