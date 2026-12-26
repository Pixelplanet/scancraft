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
