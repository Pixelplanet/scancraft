# Continue This Pass on a turntable: four weak points fixed (2026-12-26)

Branch `agent/j-20261225-235551-6543`. Simulator only (`MockDevice`, the synthetic scenes of
`return_tests.rs`); no scanner was used. The owner's rules were kept throughout: a frame that cannot be
placed is dropped, never fused at a wrong place; an axis or a turning rate is only a helper or a check,
never what places a frame; Continue Pass fuses nothing before it has found its place. No limit, test or
target was loosened; every fix came after a test that failed on the code as it was.

Commits: A `5d982214`, B `2cb3ff57` (both by the previous worker, reviewed here), C `08536998` +
`e44d19d2` + `fa1674fc`, D `f137b8ae` + `0ff46a0d`.

## A. Continue Pass finds the platter at another height — fixed (`5d982214`)

The fault: a new session looked for the platter afresh. At places 100, 111, 112 and 113 of a 150-frame
simulator pass (window 250-500 mm, the default turntable scene, Feature tracking) it took a plane about
8 mm lower (offset -217 instead of -209), cut the frame differently, and no frame was ever placed.

The fix: the continued session uses the pass's own platter — its region in the pass's frame, known from
the pass or measured from its stored views — as soon as a place is found, and as a second candidate for
cutting the frame before that. A platter that was really changed (other height, other scanner position)
stays on its own detection; that case was measured and is no worse than before. The saved and replayed
session behaves the same as the live one.

## B. The platter stops while the pass is lost — fixed (`2cb3ff57`)

The fault: cover the view for 5 s with the platter stopped, uncover it where it was and let it turn on —
the pass stayed lost for good, though Stop + Continue Pass found the place at once. The return was
refused because the platter was expected further on at the old rate (`RETURN_TURN`).

The fix: such a return is let through on evidence as strong as what Continue Pass asks (`PlaceChecks`:
points off the flat, the space other views looked through, the residual, no other place in question, no
sides that look alike). The limit itself was not widened. Turntable loss recovers on PlaceChecks when the
platter stopped; the turntable suites stayed green (scancraft-pipeline turntable 78, `mock_turntable` 19,
`pause` 4).

## C. The first frame that shows no known surface took 4-8 s — fixed (`fa1674fc`)

The fault: the wide search over all stored views ran inside one frame.

The fix, in `crates/scancraft-slam/src/recovery.rs`: the look-alike check now works in batches of 90 view
pairs per frame (`ALIKE_PAIRS_PER_FRAME`), continued on the next frame, best first. Each pair is judged by
a fast pre-filter (align, then early-out bars at 0.8x the minimum ratio, 1.5x the maximum RMSE and 0.5x
the off-plane share) and only pairs that pass are settled fully. On the loss-recovery path
(`recover_gap`) the whole check runs at once on the first frame (`AlikeCheck::finish()`), because a return
needs the verdict immediately; the locate path keeps the batched `step_alike`. The pair set is the one
`2cb3ff57` used (filtering or de-duplicating it made wrong sides rise in the measurement, so that was
reverted in `e44d19d2`).

Longest frame, before and after (test `continue_pass_bounds_work_per_frame_on_unknown_and_known_views`,
which bounds the work in fits per frame and only prints the time):

| | before (2cb3ff57) | after (fa1674fc) |
| --- | --- | --- |
| first mock frame | 426 ms | in the batch bound |
| worst frame | 882 ms | **147.4 ms** (149 fits, limit 150) |

The owner saw 4-8 s on four busy cores; the bound is now on the work, not on the clock, so a loaded
machine cannot fail the test. Known sides still lock on frame 1-2, unknown sides never lock, and no place
is found fewer than before (measurements below).

## D. A smooth round part is not refused — fixed (`f137b8ae` + `0ff46a0d`)

The tester continued passes of a plain cylinder (arcs of 100 and 180 degrees, free on a post by hand, on
a platter by hand, and in turntable mode; two noise levels; four sides shown) and all 48 cases went on at
the second frame, 53 to 173 degrees away from the truth. The commit before (`57ff8541`) did the same.

Built as a simulator test (cylinder r 32 mm, h 64 mm, flat ends, with and without a platter):
**48 of 48 locked wrong on the code as it was** (frame 1-2, 29-150 degrees off) — the tester's report
reproduced exactly. The test `continue_pass_refuses_a_smooth_round_part` failed there and now passes:
all 48 cases are refused with the reason "alike".

Why `sides_alike` said no (measured on the simulator, written down before the fix): point-to-plane
tracking cannot see a turn about a surface of revolution, so the pose slides while the cylinder is
tracked. The pass stores **one keyframe, stored pose span 0.0 degrees**; the look-alike check's "apart"
pre-filter removes the only pair, its pair set is empty, and it answers "not alike" at once. It was not
the check's starts, its limits or its apart test that failed — there was simply nothing to compare.

The fix (`crates/scancraft-slam/src/recovery.rs`, `lib.rs`): at the lock attempt on the locating path,
once per pose, the tracker asks whether the frame **would fit just as well turned about a model axis** —
not whether the part is a cylinder. It fits the frame from starts turned by 90/180/270 degrees (when the
stored-view pair check fired) or by small turns of 15/30 degrees (when the stored views show one side
only, span under 10 degrees) about each model axis, and refuses the place when a turned fit that stays
away from the candidate pose passes the same bars as the candidate itself. The axes come from the surface
itself: first a symmetry axis refined by a circle fit over the side surfels (deterministic grid and fixed
refinement steps, so a replay matches the live run), then the normal-covariance and position principal
axes, each with its own refined turn centre. A frame that shows a feature (handle, flat, slot, relief)
fits visibly worse turned, so it is still placed; a fired pair verdict stands unless every turned fit
loses clear share (margin 0.16), which keeps a marginal fit from talking its way past the verdict. The
blanket "alike" refusal in `PlaceChecks` was removed so a frame that shows its feature can still be
placed; the return path (`recover_gap`) is unchanged.

A round part whose frame shows its feature is still found
(`continue_pass_finds_a_round_part_whose_frame_shows_its_feature`): a mug's handle places the pass at the
sides that show it (under 5 mm / 3 degrees), the sides that show only the smooth wall are refused
"alike", a handle the pass never saw cannot place the frame, and a reliefed vase is found at a showing
side. Before this fix the mug was not found anywhere (measurement row `mug, true` 0/0/14); after it, one
right place appears there and the showing sides lock right.

Feature diagnostic on the flat-end cylinder scene (temporary test, since removed; cylinder r 32 h 64,
arc 180, feature at world angle 1 rad, in frame at scanner sides about 137-157; before-numbers from the
same scene on the pre-fix code):

| feature | noise | showing side 147 | hidden sides | before the fix |
| --- | --- | --- | --- | --- |
| handle +12 mm | 0.1 | refused "alike" | refused | refused everywhere |
| handle +12 mm | 0.8 | **found right** (4.1 mm, 0.75 deg) | refused "alike" | refused everywhere |
| flat -8 mm, wide | 0.1 | locked wrong, 40 deg off (171.7 mm) | wrong at 90-160, "residual" at 30/210/300 | same wrong locks |
| flat -8 mm, wide | 0.8 | refused "alike" | refused "alike" | not measured |
| slot -6 mm, narrow | 0.1 / 0.8 | refused "alike" | refused | refused everywhere |

The flat's wrong locks are **byte-identical before and after** (side 90: 171.45135 mm / 40.110607 deg in
both runs), so that is a pre-existing search weakness, not a regression; the handle and slot over-refusal
on this scene is pre-existing too (the old code refused them everywhere). On the tall post scene (no end
caps) the handle is found right at the showing sides — that is the committed mug test.

Time of the check (it runs once per Continue, 4 cores, release build): with **201 stored views**
(pair verdict fired) **157.8 ms**, plus 3.5 ms once per model for the axes; 87-110 ms on a 181-view mug
pass; 115-150 ms on the single-view round path.

Measurements before and after (the two ignored measurements, before on `f1325426`, after on `0ff46a0d`;
right / wrong / not found): **wrong did not rise and right did not fall in any row.**

`continue_pass_in_numbers` (16 rows, before -> after):

| scene | before | after |
| --- | --- | --- |
| all, false | 2/21/131 | 2/21/131 |
| all, true | 26/3/69 | 27/3/68 |
| box, false | 0/8/14 | 0/8/14 |
| box, true | 2/0/12 | 2/0/12 |
| box+rib, false | 0/5/17 | 0/5/17 |
| box+rib, true | 2/0/12 | 2/0/12 |
| jar, false | 0/1/21 | 0/1/21 |
| jar, true | 0/3/11 | 0/3/11 |
| mug, false | 0/0/22 | 0/0/22 |
| mug, true | 0/0/14 | 1/0/13 |
| twin, false | 1/7/14 | 1/7/14 |
| twin, true | 6/0/8 | 6/0/8 |
| uneven, false | 1/0/21 | 1/0/21 |
| uneven, true | 10/0/4 | 10/0/4 |
| vase, false | 0/0/22 | 0/0/22 |
| vase, true | 6/0/8 | 6/0/8 |

`continue_pass_on_a_platter_in_numbers` (20 rows): **identical in every row** before -> after (box
0/2/10 and 9/0/21, off-centre box 0/3/9 and 14/0/16, jar with small box 0/0/12, 0/0/30 and 2/0/28,
three things 0/0/12 and 29/0/1, uneven 0/1/11, 20/0/10 and 0/2/10, each in its false/true variants).

The box and the cup with a handle, asked for by the brief: the box rows above are unchanged (its 8 wrong
in `box, false` are the pre-existing short-arc unknown-side locks, not made worse), and the mug gains one
right place (`mug, true` 0/0/14 -> 1/0/13) with no wrong anywhere.

## Measurements before and after (A+B+C)

The two ignored measurements, run before (on `2cb3ff57`, A+B in) and after (on `fa1674fc`, A+B+C in):
`continue_pass_in_numbers` and `continue_pass_on_a_platter_in_numbers`, each row right / wrong / not
found. **Wrong did not rise in any row.** (For the platter measurement the "before" was re-baselined with
the current harness, because a harness fix makes locating frames go through `register_with`, as the
pipeline does; the old-harness numbers are not comparable.)

`continue_pass_in_numbers` (16 rows, before -> after, right/wrong/not found):

| scene | before | after |
| --- | --- | --- |
| all, false | 2/21/131 | 2/21/131 |
| all, true | 25/3/70 | 26/3/69 |
| box, false | 0/8/14 | 0/8/14 |
| box, true | 2/0/12 | 2/0/12 |
| box+rib, false | 0/5/17 | 0/5/17 |
| box+rib, true | 2/0/12 | 2/0/12 |
| jar, false | 0/1/21 | 0/1/21 |
| jar, true | 0/3/11 | 0/3/11 |
| mug | 0/0/22, 0/0/14 | same |
| twin | 1/7/14, 6/0/8 | same |
| uneven | 1/0/21, 10/0/4 | same |
| vase, false | 0/0/22 | 0/0/22 |
| vase, true | 5/0/9 | 6/0/8 |

`continue_pass_on_a_platter_in_numbers` (20 rows): wrong identical in every row; right net +3
(jar/small box/true/true 2 -> 3, three things 27 -> 29). Full tables are in the job's working notes; the
per-case detail prints with `EVAL_ROWS=1`.

## Tests run at the end state (`6c8ddac9`; code identical to `0ff46a0d`, docs only on top)

- `scancraft-slam`: **189 passed, 0 failed, 3 ignored** (the two number measurements above);
  `return_tests` 44 passed, including the two new D tests and the C bound test. Exit code 0, no warnings.
- `scancraft-pipeline`: **all 14 test binaries ok, exit code 0, 0 failed** (193 passed in total):
  lib 117 passed + 2 ignored (pre-existing `dots` diagnostics), `mock_turntable` 20 passed, `pause` 4
  passed, the `turntable` module 76 passed, `turntable_table_markers` 11, `tracking_gates` 9,
  `track_bench` 12, `marker_pass_refine` 5, `colour_geometry` 4 + 20 ignored (pre-existing
  benchmarks), the rest small. No test was newly ignored.
- Both suites were re-run once more on the final pushed HEAD after the doc commits: same numbers,
  exit codes 0, no warnings.
- Everything with `CARGO_INCREMENTAL=0 cargo test --release -j 4 ... -- --skip discovery`; exit codes read.

## What stays open

- **D, what the turned-frame check does not cover.** The return-after-a-loss path (`recover_gap`) runs
  only the stored-view pair check, not the turned-frame check (a return needs its verdict at once). A
  side that no stored view shows is not found (as intended: turn a known side to the scanner). Unknown
  sides of a box scanned over a short arc can still lock wrong (pre-existing; the `box, false` row keeps
  its 8 wrong, unchanged by D). A very shallow relief may still be refused (the clear margin 0.16 sits
  between the measured handle drop 0.182 and a marginal 0.147). On the flat-end cylinder scene a wide
  shallow flat still locks about 40 degrees wrong at low noise and the handle and slot are still
  over-refused there — all pre-existing, byte-identical before and after this fix (table above); why the
  turned-frame check does not catch the flat's wrong lock is not yet diagnosed.
- Memory while saving a long session (7.3 GB on 15 passes) — untouched, still open in 4.18.
- All numbers are simulator numbers; no live scanner was used.

## Appendix: the D diagnostic, now a committed test

The case was first built as a temporary test that fails on the code as it is (recorded verbatim in
`f1325426`). It is now the committed test `continue_pass_refuses_a_smooth_round_part` in
`crates/scancraft-slam/src/return_tests.rs`, together with its counterpart
`continue_pass_finds_a_round_part_whose_frame_shows_its_feature`; the `cylinder` scene helper lives next
to them. Measured on the code as it was (`f1325426`): plain cylinder 48 of 48 continued at frame 1-2,
wrong (29-150 degrees off); in `AlikeCheck::new` the cause is visible directly: with one stored keyframe
`spread()` yields a single a-view and b-view, `apart()` removes the only pair, `pairs` is empty and
`step()` returns `Some(false)` at once.

## E. A side that the pass never saw, taken for one that it knows — fixed (2026-12-26, second round)

A pass that has not gone round the part does not know that a side it never saw looks like one it knows.
The look-alike checks (D and the pair check) compare what the pass has stored, so they say "not alike",
and such a side passed every gate a quarter or half turn off. The version before points A to D did the same.

What tells the two apart is how the frame lies on the model compared with the view that the pass stored
there. Measured over 12 replays of recorded turntable passes, every frame taken as a possible start (1372
right and 550 wrong places): within 3 degrees of a stored view the right place lies at 0.95 to 1.25 times the
residual of that view (5 to 95 %) and shows no more unknown surface; a wrong one lies at 1.31 to 1.97 times and
shows 7 to 14 % more. Away from every stored view (6 degrees, 10 mm) there is nothing to compare with; there the residual
has to stay within 0.75 of the limit for five frames in a row. A residual under 0.15 mm never counts
against a place. Code: `Tracker::looks_known`, `Place::is_sure`.

| rule, worked out on the 12 replays | right | wrong | not found |
| --- | --- | --- | --- |
| before (two frames agree) | 137 | 79 | 192 |
| compared with the stored view, else 0.75 for 5 frames | 117 | 0 | 291 |
| the same with 0.8 | 128 | 6 | 274 |

Waiting longer showed two more faults, both fixed:

- **A followed place had to be reached afresh.** The lock asked on every frame for a start from a stored view that
  leads to the same place. A part that turns on leaves the stored views behind, and the pass was never placed. Such a
  start is now asked for once; from then on the place is followed (`Place::note_reached`).
- **A guessed platter.** A pass whose platter was never in view was tracked without a cut. After Continue it got one,
  measured out of its stored views; most of what that cut leaves is unknown to the pass, and it lost its place on
  the next frame. With no platter in view only one that is known from the pass is taken now
  (`pass_region_known` in `anchor_after_locate`), whichever cut the frame was placed with.

**The real app code on six recorded passes** (75 stops: 0, 20 and 60 frames missed, each in its own run, a new
session as in the app; right = within 10 mm and 3 degrees of the uninterrupted run):

| | right | wrong | not found | lost again after a right start |
| --- | --- | --- | --- | --- |
| before points A to D | 32 | 2 | 41 | 0 |
| now | 32 | 0 | 43 | 0 |

**Simulator** (right/wrong/not found, points A to D -> now). `continue_pass_in_numbers`: all, side not seen
2/21/131 -> 2/15/137; all, side known 27/3/68 -> 31/4/63 (one more is 6.0 mm off, the limit for right is 5 mm); box + rib, not seen
0/5/17 -> 0/0/22; uneven, known 10/0/4 -> 11/0/3; vase, known 6/0/8 -> 9/1/4.
`continue_pass_on_a_platter_in_numbers`: uneven, side not seen 1 and 2 wrong -> 0; box, known 9 -> 8 right; box off centre
14 -> 13; three things 29 -> 27; the other rows as before.

**What stays.** A side that has exactly the shape of a known one and that the pass never saw (a plain box: 8
wrong places; a part with two equal halves: 7) cannot be told apart by shape. Colour or markers can. The
replays are all turntable passes in Hybrid HD: a handheld pass, or a scanner that stands further away than before and so
measures with more noise, is not covered by them.

## F. The independent review's seven points, measured (2026-12-26, agent pool job j-20261226-134827-87b6)

Base `2bd8f064` (`agent/continue-fix2`), head `d92a1147`. All numbers are simulator numbers. The measuring
programs are the review's own, wired in as `#[cfg(test)] mod continue_probes` (point 0, `912a01db`), every one
`#[ignore]` with a doc line, run as
`cargo test --release -p scancraft-slam --lib continue_probes::<name> -- --ignored --nocapture`.
"Before" = the base code with the probes wired in, "after" = the head; the same binary layout and settings on
both sides. Outputs kept outside the repo; the tables below are the comparison.

### Point 1 (HIGH): a round part off the platter's centre went on at a wrong place — fixed (`2bd00012`), cost written down

Root cause, confirmed on the base: the stored poses of a round part 25 mm off the centre slid over 12.3-14.3
degrees (probe_round prints the span) — too little for the stored-view pair check (sides more than
`SIDES_APART_DEG` = 45 apart), too much for the old single-view condition (under 10), so neither look-alike
check ran and Continue locked wrong. Fix, as the review tried it: the turned-frame check now runs whenever the
pair list is empty (the `alike_single_view` condition dropped in `needs_turned_check`, `alike_verdict` and the
lock attempt; `AlikeCheck::single_view`, the atomic and `SINGLE_VIEW_DEG` removed). Committed test
`continue_pass_refuses_a_round_part_off_the_platters_centre` (off-centre cylinder r 20/32 on a platter disc,
arc 180, four sides, both turntable settings, two noises): fails on the base (locked wrong on frame 1,
67.7 mm / 18.8 degrees off), passes now.

`probe_round`, "platter off 25", arc 180 (right/wrong/none over 4 sides each):

| row | before | after |
| --- | --- | --- |
| r20 tt=false noise 0.1 / 0.8 | 0/4/0, 0/3/1 | 0/0/4, 0/0/4 |
| r20 tt=true noise 0.1 / 0.8 | 0/3/1, 0/2/2 | 0/0/4, 0/0/4 |
| r32 tt=false noise 0.1 / 0.8 | 0/4/0, 0/4/0 | 0/0/4, 0/0/4 |
| r32 tt=true noise 0.1 / 0.8 | 0/3/1, 0/3/1 | 0/0/4, 0/0/4 |

26 of 32 wrong before, 0 of 32 after (every side refused: a smooth round part cannot be placed by shape
alone). Over all 80 probe_round rows no row gained a wrong lock; two `ripple` rows went from 1 wrong to 0.

Right places, before vs after, over the whole probe set:

- `probe_fuzz` (seeds 0..60 by hand) and `probe_fuzz` with `PLATTER=1` (seeds 0..17): **identical row by row**
  — hand: right 246, near 6, wrong 30, none 438; platter: right 7, near 5, wrong 3, none 189, both sides.
- `probe_continue` (19 shapes x arcs 20,30,40,60,100,200 x 3 noises x 12 sides = 4104 side-cases): wrong
  700 -> 606 (-94), right 512 -> 501 (net -11: twelve lost, all on known sides of the hex and oct prisms at
  arcs 20-40 — genuinely symmetric shapes: turned 45/60 degrees the frame fits within the gate — and one
  gained, uneven arc 200 known side), near 7 -> 7, none 2885 -> 2990. Unknown-side rights are unchanged
  (131 -> 131) and 20 rows reduced wrong locks.
- `continue_pass_in_numbers`: wrong did not rise in any row (all, known 27/3/68 -> 26/2/70; jar, known
  0/3/11 -> 0/2/12; vase, known 6/0/8 -> 5/0/9).
- `continue_pass_on_a_platter_in_numbers`: wrong did not rise in any row either, but the known-side rows lose
  right places where nothing wrong was locked before — **the cost of the fix, written down in open-issues
  4.18**: three things 28/0/2 -> 19/0/11, uneven 19/0/11 -> 11/0/19, box 8/0/22 -> 0/0/30, box off centre
  13/0/17 -> 4/0/26, jar + small box 2/0/28 -> 0/0/30 (each x both turntable settings where listed).

Attribution (a binary built at `2bd00012`, point 1 only, run on the flagged rows): the widening itself causes
every one of them; point 3 is excluded by code reading (`view_starts` is semantically identical before and
after, and `locate_sweep_frames` is called only by the pipeline), point 4 by the same rows coming out
identical on the point-1-only binary. Cause of the platter cost: on a flat platter a fit turned about the
vertical axis keeps its point-to-plane share within the local margin (0.10): the displaced object
points keep their height above the platter and become outliers, but the objects are under ~10 % of the
frame's points (the frame is mostly platter), so the share drop stays inside `TURN_LOCAL_MARGIN` and
`fits_turned` calls the frame "alike turned". A follow-up that also required the turned fit to pass the
visibility-conflict gate was implemented, measured **inert** (not one row of probe_round, probe_continue, both
number tables or the slam suite changed — the platter dominates the agree count, so the conflict fraction
stays under the 0.08 limit) and reverted; directions that may separate the cases are listed in open-issues
4.18. The owner's ranking (a wrong lock is the worst outcome, then a refusal of a right place) is satisfied in
probe_continue and probe_fuzz, and not in the platter number table; that table is the open issue.

### Point 2 (MEDIUM): right places refused when the frame is noisier than the pass — measured, left as is

`looks_known` is not the blocker. Every row of `probe_noise` (4 scenes x 2 pass noises x 5 frame-noise factors
x 7 known sides = 40 rows) is identical on the base, on the after code, and on `c5a550b2` — the code before
the Continue work, where `looks_known` does not exist at all — including the refusal reasons
(`{"residual": n}`). A diagnostic with the view comparison in `looks_known` disabled gave the same rows again.
The refusals at frame-noise factor 1.7-3 come from the residual fence that already existed at `c5a550b2`
(`refuses_place`'s `fit.rmse_mm > checks.max_rmse`, the stored fence x `RETURN_RESIDUAL`), not from the
comparison with the stored view. Wrong locks: 0 in every row, before and after. Loosening `looks_known` would
gain no right place here and would risk the wrong locks it removed in section E (79 -> 0 on the recorded
passes), so the rule stays as it is. Separating a frame's own roughness from the fit residual (the review's
suggestion) remains an option if a case appears where the fence, not the noise, refuses a right place.

### Point 3 (LOW): `locate_sweep_frames` said half of what the search needs — fixed (`c7a47e5b`)

One shared grouping (`spread_views` + `locate_sweep_frames_for`, `LOCATE_VIEWS_PER_FRAME` = 32 starts a frame)
feeds the locating sweep and the recovery path, so the pipeline can no longer change the platter cut before all
views were tried with it. Test `locate_sweep_frames_says_what_the_locating_search_needs` (96 starts; fails on
the old 64-grouping).

### Point 4 (LOW): a turned-check refusal stayed while the pose was near — fixed (`271a79bd`)

`alike_turned` carries the locating attempt it ran on; the verdict is reused while the pose is near and fewer
than `TURNED_REASK_FRAMES` = 5 frames have passed, and asked again after that (also for a refusal that came
from a partly covered frame). Cost bounded: the existing bound test passes (re-ask frames measured 17 search
fits against 5 on cached frames, limit 150). Test
`continue_pass_asks_the_turned_check_again_after_five_frames` (fails with the rule off).

### Point 5 (LOW): three rules had no test that fails without them — fixed (`d92a1147`)

Each new test was seen failing with its rule switched off (temporary edits, reverted):

- `continue_pass_locks_only_once_the_look_alike_check_has_finished`: a full-turn pass stores 361 views and the
  pair check needs three frames; on the second frame a place is already confirming, and with the gate off that
  frame locks (0.08 mm) before the check could have refused it.
- `continue_pass_follows_a_place_an_independent_start_reached_once` (`Place::note_reached`): a turntable pass
  continued while the platter turns on leaves the stored views behind; with the rule off the pass is never
  placed in eight frames, with it the place reached once locks right on frame 6 (0.04 mm).
- `continue_pass_residual_floor_admits_a_frame_no_rougher_than_its_own_noise` (`VIEW_RESIDUAL_MM` = 0.15 mm in
  `looks_known`): a frame ten times noisier than the clean pass lies on the model at 0.089 mm — over
  `VIEW_RESIDUAL` times the stored view's residual, under the floor — and must still look known; without the
  floor the verdict is Worse.

### Point 6 (LOW): the late-loss widening of the turntable crop — measured, not changed

The line in question (`crates/scancraft-pipeline/src/turntable.rs`, the `lost >= 30` branch of the crop
widening) uses `volume_drift_mm` — the per-frame displacement of the object region in the sensor frame,
measured while tracking cleanly — where the old line used `step_drift_mm()` (commit `2cb3ff57`, on top of
`5d982214`). Measured old line against new line on the 30 turntable-motion cases of `tools/eval/track.sh`
(handheld cases excluded — the line lives in `TurntableFilter`; the two `color-nosupport-*` cases cannot run in
this build, "cannot switch the turntable plane off", in both): **all 30 cases identical in every metric**
(lost, lost_longest, bad frames, wrong-pose share, tracked share, coverage, worst rotation/translation,
surface median/p95, points fused), including the ten cases with a loss longer than 30 frames (lost_longest
77-170: color-held 125, color-table-26 133, color-table-fast 77, color-table-normal 142, color-uneven 170,
feature-held 124, feature-held-fast 126, feature-table-fast 77, feature-table-normal 142, feature-uneven 170).
The turntable loss tests of the pipeline suite, old line against new line (worktree at `d92a1147` with the
one-line revert, everything else identical): every test binary identical in counts except `tests/pause.rs` — on
the old line `a_platter_stopped_during_an_unpaused_loss_recovers` **fails** (the flat-cover case: after a half
turn, a 5 s cover with the platter stopped and a flat 3500 mm cover depth, the pass never re-locates within the
25 frames the test allows — "flat: stayed lost after 5 s stop: no_fit"), reproduced twice (once under load, once
isolated); on the new line it passes, in the full suite and isolated. All other binaries identical (194 passed,
24 ignored over 14 binaries on the new line; the old line runs the same counts everywhere else, the four
binaries after the failing one re-run separately with `--no-fail-fast`: 12, 9, 3, 11 passed, all ok). So the
change is **not worse anywhere measured; it is better in this one place** — the two drift measures widen the
late-loss crop differently in this scenario and only the new one lets the flat-cover recovery find a fit. The
change is left as it is, as the review asked. (The benchmark scenes evidently do not separate the two measures;
this loss test does. A moving-scanner scan on the real scanner is the case that could separate them further.)

### Point 7 (LOW): written down

Open-issues 4.18, next to the Continue Pass entry: after a loss on the turntable a place that agrees with the
platter's rate is taken although other sides look the same; if the platter was turned by hand meanwhile the
return is 60-180 degrees off (box with a rib: 3 of 6). Pre-existing; to be decided by the colour of the sides
(branch `agent/colour-place`), not by the rate. Documentation only (`9b97d64d`).

### Tests run at the end state (`d92a1147`)

- `cargo test --release -p scancraft-slam --lib -- --skip discovery`: **196 passed, 0 failed, 9 ignored**,
  rc=0 (the ignored ones are the probes and the private-recording tests).
- `cargo test --release -p scancraft-pipeline -- --skip discovery`: **194 passed, 0 failed, 24 ignored** over
  14 test binaries, rc=0.
- `cargo test --release -p scancraft continue -- --skip discovery` (the app's Continue tests): **26 passed,
  0 failed, 1 ignored** (needs the private recordings), rc=0.
- Point 6's old-line comparison runs are described in point 6 above; the before/after probe outputs are kept
  outside the repo (several MB of tables).
- All simulator numbers; no scanner and no Windows in this sandbox, so nothing here is a live-scanner or a
  real-window check.
