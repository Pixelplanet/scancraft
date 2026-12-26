# Continue This Pass on a turntable: three weak points fixed, one found (2026-12-26)

Branch `agent/j-20261225-235551-6543`. Simulator only (`MockDevice`, the synthetic scenes of
`return_tests.rs`); no scanner was used. The owner's rules were kept throughout: a frame that cannot be
placed is dropped, never fused at a wrong place; an axis or a turning rate is only a helper or a check,
never what places a frame; Continue Pass fuses nothing before it has found its place. No limit, test or
target was loosened; every fix came after a test that failed on the code as it was.

Commits: A `5d982214`, B `2cb3ff57` (both by the previous worker, reviewed here), C `08536998` +
`e44d19d2` + `fa1674fc`.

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

## D. A smooth round part is not refused — found and diagnosed, NOT fixed

The tester continued passes of a plain cylinder (arcs of 100 and 180 degrees, free on a post by hand, on a
platter by hand, and in turntable mode; two noise levels; four sides shown) and all 48 cases went on at
the second frame, 53 to 173 degrees away from the truth. The commit before (`57ff8541`) did the same.

Built as a simulator case (cylinder r 32 mm, h 64 mm, flat ends, with and without a platter): **48 of 48
lock at frame 1, wrong** (29-150 degrees off, 105-483 mm) — the tester's report reproduced exactly.

Why `sides_alike` says no: **the pass stores only one keyframe, stored pose span 0.0 degrees.**
Point-to-plane tracking cannot see a rotation about a surface of revolution, so the pose slides while the
cylinder is tracked, no second keyframe is ever stored, and the look-alike check has no pair of views
more than 45 degrees apart (its "apart" pre-filter). It can never fire, `alike` stays `None`/`false`, and
Continue Pass takes the first fitting place. It is not the check's starts, its limits or its apart test
that fail — there is simply nothing to compare.

Also measured (same diagnostic): a round part with a handle or a slot is refused "alike" at **all** sides,
including the known ones (over-refusal — the feature is a small share of the points and the bars do not
see it); a cylinder with one flat locks about 40 degrees off at some known sides and is refused as
"residual" at others. From the platter measurement's rows: a round jar is refused "alike" once the pass
has seen about 130 degrees of it (stored poses span enough), and not at a 40-degree arc.

What was tried: bisecting the check's configurations (starts, apart angle, fit bars) — none can fire
without two stored views far apart, so no configuration of the current check answers this case. The
direction that would answer it, written down in `docs/open-issues.md` 4.18: ask whether the frame would
fit just as well **turned about the part's own axis** (fit the source from the confirming pose turned by
90/180/270 degrees about the model's axes and refuse when a turned fit passes the same bars), not only
compare stored views. That is a new check with its own before/after measurement (wrong may not rise and
right may not fall in any row of the two number measurements); it was not started because the remaining
time did not allow doing it with its tests. The code is left as it was; only the text of 4.18 is corrected
(it said a "jar" is refused, which is true only once the stored views span enough angle).

## Measurements before and after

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

## Tests run at the end state (`fa1674fc`)

- `scancraft-slam`: 187 passed, 0 failed, 3 ignored (the two number measurements above).
- `scancraft-pipeline`: all 14 test binaries ok (turntable 78, `mock_turntable` 19, `pause` 4/4).
- `return_tests` 41 passed; `continue_pass_looks_at_every_side_first` green; the new C bound test green.
- Everything with `CARGO_INCREMENTAL=0 cargo test --release -j 4 ... -- --skip discovery`; exit codes read.

## What stays open

- **D, the smooth round part** (above): root cause known (one keyframe, pose slides about the axis), fix
  direction documented, not implemented. A round part with a handle or slot is also over-refused today.
- Memory while saving a long session (7.3 GB on 15 passes) — untouched, still open in 4.18.
- All numbers are simulator numbers; no live scanner was used.
