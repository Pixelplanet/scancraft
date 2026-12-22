# Placing a pass by hand: Flip, Move / Turn, Two Sides (2026-12-22)

Branch `agent/manual-align` on `1a3dc3b`. Library `crates/scancraft-align/src/manual.rs`, app
`apps/scancraft/src/app_place.rs`, measuring example
`crates/scancraft-synth/examples/synth_manual_place.rs`. No scanner used, no window opened.

**Result:** Move / Turn and Two Sides meet their targets. Flip works, but **its target is not
claimed**: only 2 passes of the fixed list counted as holdable when the list was fixed (5 were
needed). Of all 7 passes, 4 end on the truth.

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

- A fit that slides back to the old placement or goes too far is dropped, and the message says so.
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
| box_edges | yes | 180.0 / 61.9 | 88.5 / 52.3 | **90.0 / 52.9** | **Good (wrong)** | 1.7 |
| flat_vents | yes | 180.0 / 64.9 | 44.0 / 38.9 | 0.05 / 0.13 | Poor | 2.1 |
| heldout_faces_a | no | 180.0 / 68.1 | 51.6 / 39.3 | **51.6 / 40.1** | Poor | 2.0 |
| heldout_faces_b | no | 180.0 / 46.6 | 28.8 / 28.9 | 0.17 / 0.21 | Uncertain | 1.2 |
| plate_screws_bosses_ribs | no | 180.0 / 68.4 | 44.3 / 34.2 | 0.08 / 0.15 | Good | 4.3 |
| shell_three_pass | no | 177.2 / 72.9 | 3.1 / 40.5 | 0.15 / 0.15 | Uncertain | 9.1 |
| align_no_overlap | see below | 180.0 / 107.8 | 72.6 / 95.9 | **kept by hand** | guess | 0.9 |

`align_no_overlap` passes the rule only on paper: the two passes share no surface, so
`refine_fine` has nothing to move and returns the truth it was given; `fit_from` finds nothing.

Rates: 4 of 7 passes; 1 of the 2 that were marked holdable. The final `fit_from` holds 6 of the 7
from the exact truth, so by that later measure it is 4 of 6. That is still under 80 %.

**Why three miss:**

- **box_edges:** no pass axis near the needed one (44° off). Align Pass left the box with its long
  side across the other one's. After the flip it is a quarter turn off, and the fit there looks
  Good. This is the one "wrong but Good" case. It needs Move / Turn (90°) as well.
- **heldout_faces_a:** no pass axis near the needed one (26° off), and clutter left by the
  isolation. 69 % of what is taken for pass 1's object is table, so its edges cannot be lined up.
- **align_no_overlap:** nothing to hold on to (above), and no axis near (36° off).

**Clutter is what these passes have in common.** In six of the seven, 9 to 29 % of the points taken
for the object are table or blocks beside it. Two steps deal with that: loose pieces beside the
part are left out of the box and the fit, and for a flat pass the fit also starts with the long
edges lined up. They took the rate from 0 to 4 of 7. With the exact object instead
(`--truth-isolation`) Align Pass itself is right on all of the list but two: box_edges, where Flip then
ends at 0.03° / 0.08 mm, and align_no_overlap. So **cleaning the pass first helps more than
flipping it.**

**More flips** (`folded`): each of the 15 passes was put half a turn wrong about each axis of its
box, fitted there, then flipped back. 35 of 45 end within 1° / 1.5 mm, none is wrong but Good. This
is an easier test, because the wrong placement was made from the truth with the tool's own axis.
Misses: align_no_overlap (3), align_rim_trimmed (3; it slides along its rim from the truth too),
perforated_grille_same_side (3; the fit jumps along the repeating holes to 24.8 mm off, Uncertain),
shell_three_pass pass 3 (1, too far).

## 3. Move / Turn

Five scenes, fixed order, 10 random starts each of 0-10° and 0-10 mm. Within 0.5° / 1 mm:

| Seed | Result |
| --- | --- |
| 1 (used while tuning) | 50 of 50 |
| 2, 3 (before the last change) | 49 of 50, 50 of 50 |
| **4 (reported, final version)** | **50 of 50**, 0.7 s per fit |

Scenes used: shell_two_pass 2, shell_three_pass 3, flat_two_pass_offset 2, flat_two_pass_tilt 2,
flat_vents_same_side 2. Skipped: perforated_grille_same_side 2 (24.8 mm off from the exact truth).

How far off a start may be (seed 5, exactly this turn and this shift):

| Start, ° and mm | Raw fit right | Right after the limits | Wrong but Good, of 50 |
| --- | --- | --- | --- |
| 2 | 100 % | 100 % | 0 |
| 5 | 100 % | 100 % | 0 |
| 10 | 98 % | 98 % | 1 |
| 15 | 82 % | 82 % | 9 |
| 20 | 76 % | 32 % | 5 |
| 30 | 52 % | 0 % | 2 |

A pass put within about 10° and 10 mm fits. Beyond that a flat part can settle one feature
further along and still look Good, so the result has to be looked at.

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

## 5. Limits and what they rest on

| Limit | Value | Measurement |
| --- | --- | --- |
| Move / Turn, fit may move the pass | 20° / 25 mm | starts of 10° and 10 mm fit back in 98 % or more; from 20° on the raw fit is wrong in a quarter of the trials |
| Flip, fit may move the pass | 20° / 60 mm | the middle of the box is only a guess at the point of the turn: 40.5 mm was needed on shell_three_pass |
| Flip, flat pass, turn in its plane | 60° | 29 to 52° were needed on four plates; 90° stays out because a nearly square plate also fits a quarter turn off |
| Wall, one thickness typed | ± 0.8 mm | the search needs two starts that agree |

The two Flip limits were chosen on the fixed list itself, so its rate is not an independent test.

**Times** (PC in use by others): Flip fit 1-9 s, Move / Turn 0.3-0.7 s, pass axes under 0.3 s. Live
preview of a 680 000 point pass: 66 ms with every point (slowest 95), 12.5 ms thinned to about
136 000 points while the numbers change (slowest 17); all points come back after 0.2 s at rest.

## 6. The automatic search is unchanged

`synth_align --truth` and `--truth --truth-isolation` over all 15 passes, base binary against this
branch: every line is the same apart from the seconds. None of the search modules (`global.rs`,
`graph.rs`, `thin_wall.rs`, `quality.rs`, ...) was changed.

**Hand-placed passes later:** Refine All refits them and keeps the "by hand" doubt. Align All places
every pass anew and does not start from the hand placement, so it can propose the old wrong
placement again; Reject keeps the hand one. This was read in the code and not run.

## 7. Tests

| Suite | Passed | Failed | Ignored |
| --- | --- | --- | --- |
| `scancraft-align` | 124 (12 new) | 0 | 13 |
| the same, real scans (`real_data`, `real_data_trim`, `real_data_wall`) | 6 | 0 | - |
| `manual_place`, its two ignored tests (all sheets, real S2 to S1) | 2 | 0 | - |
| `scancraft-synth` | 34 | 0 | 3 |
| `scancraft` (`--skip discovery`, 12 threads) | 712 (14 new) | 0 | 30 |

Limits of older tests are unchanged. An earlier full app run on the same code, with the PC loaded by
other builds, had 18 failures, all of them time limits: 12 of the new tests ("the job did not
finish in 300 s") and 6 older capture tests ("timed out waiting for frames"). The new tests alone
took 22 s and passed, and the full run after that passed.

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
- *Project without the new key:* it failed on its premise when the doubt was removed, not on reading an
  old file.

## 8. To look at on a real screen

- The three cards: layout, wrapping, the note at the end.
- The ribbon at the smallest window with the new By Hand group.
- How smoothly the live preview follows typing, dragging a number and held arrow keys on a large pass.
- Keys: whether the arrow keys also move the focus between fields after a click in the card, and that
  they do nothing to the pass while a number is being typed.

## 9. Open

- **Flip on cluttered passes** (3 of 7 missed). Next steps: say in the card that a pass with table left
  in it should be cleaned first, and offer a quarter turn next to the three half turns (box_edges).
- **A wrong fit can look Good** after Flip (box_edges) and after Move / Turn starts of 15° / 15 mm or
  more. The user has to look; the automatic ambiguity check does not run for hand placements.
- **Repeating holes** pull the fit one pitch along (perforated_grille_same_side), even from a right
  start. Fit from here off keeps the placement.
- **Not done:** Flip on `revo-scraper-v1` (optional in the task), and nothing was tried in the window.
