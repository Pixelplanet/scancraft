# Color and Feature on the turntable must not follow the still background (2026-12-29)

Branch `agent/j-20261229-223954-8b0f` (base `agent/next-1231`). Open-issues 4.29: in five real
recordings the part on the turntable stood outside the depth range; the depth showed only what
stands still, the pass said "tracking" and its poses stood still while the part turned in the
colour pictures. Everything fused in such a pass is worthless and the user sees it only at the
end.

## Checklist

- [x] 1. The case rebuilt in the simulator (part nearer and farther than the depth range, desk and wall inside it; Color and Feature, Hybrid HD and Full-field HD, 0.5 / 1 / 4 degrees a frame, five noise seeds); how many frames are "tracked" at a wrong pose today written down — section 1, with the reduced matrix over both speeds and light sources (`the_case_summary_today` / `the_case_summary_noticed`, ignored; the full five-seed matrix is `the_case_today` / `the_case_noticed`)
- [x] 2. Noticed while scanning: pictures that change steadily while the shape says "nothing moves" are not tracking; the frames end as lost, nothing more is fused, one plain sentence tells the user what to do (move the scanner nearer or farther, with the distance if known); what was fused wrongly before it was noticed does not stay in the pass without a word — sections 2-4; after the review the release also restarts the region search so the pass scans the part that came back (finding 2 below)
- [x] 3. Quiet in every honest case (turntable still at the start, stops, changes speed; plain part without texture; hand or person moving in the background; screen or lamp flickering; scanner moved by hand around a still part; markers on the turntable); false alarms measured over the tracking benchmark and all turntable tests: zero, and no tracked frame lost that was right before — section 5 and finding 5 below: the honest matrix now runs without the seeded missing frames, checks its baselines track right, and asserts identical counts and median pose error off/on on every row; the tracking benchmark off against on is stated there with its actual scope. Known limit (finding 4): a steadily scrolling background behind a still, correctly tracked part alarms the same as the part out of range — pinned by a unit test, listed in section 6
- [x] 4. Costs at most 1 ms per frame on average; measured — section 5 (rerun after the gap fix on an idle machine: 0.27 ms/f honest, 0.89 ms/f busiest, under the 1 ms budget)
- [x] 5. Old recordings replay as they were made (capture settings, `COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES`) — section 4; pinned by `a_session_replays_with_the_still_background_notice_it_ran_with_and_an_old_one_off`; the reviewer found no path that changes an old replay
- [x] 6. Final checks: all tests of the touched crates, all app tests, `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`; every fix has a test that fails without it; committed and pushed — verification list below (pipeline+slam exit 0, app 1315 passed / 0 failed, Windows cross-check exit 0; commits 507ab359, cb892feb and this one)

## 1. The case today

Rebuilt in the simulator (`crates/scancraft-pipeline/tests/still_background.rs`): a textured vase
or box on the turntable at 150 mm (nearer than the 200-600 mm window) or 750 mm (farther), the
desk and wall inside the window, Color and Feature tracking, Full-field HD and Hybrid HD, 0.5 /
1 / 4 degrees a frame, five noise seeds per scene (`the_case_noticed`, ignored; the reduced
matrix below is `the_case_summary_today`, 3 seeds, 150 frames a pass).

Today (notice off), tracked / wrong / lost over 3 seeds, 1 degree a frame:

| Scene | Light | Tracked | Wrong | Lost |
| --- | --- | --- | --- | --- |
| far-box | Full-field HD | 422 | 419 | 0 |
| far-box | Hybrid HD | 422 | 419 | 0 |
| near-vase | Full-field HD | 157 | 152 | 265 |
| near-vase | Hybrid HD | 157 | 151 | 265 |

The far case is the brief's case exactly: the pass says "tracking" for every one of the 422
frames while its poses follow the still desk and wall (419 of them over 1 degree or 5 mm off the
truth). The near case tracks wrongly until the tracker loses on its own. 4 degrees a frame looks
the same; 0.5 degrees is slower to accumulate and some seeds track fewer frames.

The reduced matrix over both speeds, both light sources and both tracking modes (notice off,
`the_case_summary_today`, ignored, 3 seeds, sums over the seeds; the per-frame ms column of the
test output is not quoted — a parallel matrix run is not a cost measure, section 5 is):

| Light | Tracking | Scene | Step | Tracked | Wrong | Lost |
| --- | --- | --- | --- | --- | --- | --- |
| Full-field HD | Color | near-vase | 1 deg | 157 | 152 | 265 |
| Full-field HD | Feature | near-vase | 1 deg | 247 | 242 | 175 |
| Full-field HD | Color | far-box | 1 deg | 422 | 419 | 0 |
| Full-field HD | Feature | far-box | 1 deg | 422 | 419 | 0 |
| Full-field HD | Color | near-vase | 4 deg | 157 | 153 | 265 |
| Full-field HD | Feature | near-vase | 4 deg | 247 | 243 | 175 |
| Full-field HD | Color | far-box | 4 deg | 422 | 416 | 0 |
| Full-field HD | Feature | far-box | 4 deg | 422 | 416 | 0 |
| Hybrid HD | Color | near-vase | 1 deg | 157 | 151 | 265 |
| Hybrid HD | Feature | near-vase | 1 deg | 157 | 151 | 265 |
| Hybrid HD | Color | far-box | 1 deg | 422 | 419 | 0 |
| Hybrid HD | Feature | far-box | 1 deg | 307 | 304 | 115 |
| Hybrid HD | Color | near-vase | 4 deg | 157 | 154 | 265 |
| Hybrid HD | Feature | near-vase | 4 deg | 253 | 250 | 169 |
| Hybrid HD | Color | far-box | 4 deg | 422 | 416 | 0 |
| Hybrid HD | Feature | far-box | 4 deg | 307 | 301 | 115 |

With the notice on (Full-field HD; Hybrid HD is excluded, section 3), the reduced matrix
(`the_case_summary_noticed`, ignored, same rows as above): far-box Color 1 deg tracked-wrong
419 -> 73, noticed 3/3 seeds, every frame after the alarm held and nothing fused; near-vase Color
152 -> 22, noticed 2/3 (one seed's tracker loses before the evidence accumulates, section 6);
Feature similar (far-box 419 -> 73 noticed 3/3, near-vase 242 -> 28 noticed 3/3). The Hybrid HD
rows are bit-identical to the notice off — the gate refuses them. After the review fixes the
far-box wrong count moved from 57 to 73: the gap now stays short when the match rate collapses
(finding 3 below), so on a slow far turn the evidence accumulates over shorter intervals and the
alarm comes a little later — the notice still fires on every seed and nothing fuses after it,
and the fast turns that were never noticed at all are now noticed.

## 2. The detector

`crates/scancraft-pipeline/src/still_background.rs`. The notice samples the pass's picture (the
colour picture, or the left IR image where a pass has no colour) a few times a second, on device
time, and matches its features against the previous sample. Three questions per interval:

- **Did the picture move?** Matches that moved 4 px or more between samples.
- **Has the moving surface no depth in the scan's range?** A moved match is blind when its pixel
  has no depth, or a depth outside the window.
- **Does the scanner's pose explain the motion?** Only matches with a *measured* depth in range
  can prove this: the point at its measured depth, carried through the pose change, must land on
  the reference pixel (3 px). Matches without depth cannot prove anything either way — an earlier
  version swept a depth segment from 80 to 1500 mm and "explained" almost anything (68 of 92
  matches on a still scanner), which reset the evidence on the very passes the notice exists for.

An interval is suspicious from 6 moved, blind matches, at least half of the moved matches blind,
and 6 of them coherent (each with 3 neighbours including itself within 64 px, cosine above 0.7).
The alarm needs 3 suspicious
intervals in one run spanning 350 ms with 30 px of summed flow, and the centroid must not shift
along the flow (a passer-by crossing the view is not a part turning in place). A flow that
reverses against the previous interval starts a new run (a hand waving goes back and forth; a
turntable keeps turning the same way).

**The notice judges only while the pass claims to track** (Tracking or Slow). A pass that already
says Lost needs no notice, and judging there false-alarmed on an honest scene whose tracker had
lost for other reasons (a textureless part the host stereo could not see): all its suspicious
intervals accumulated during the lost stretch.

Sampling gaps grow from 150 ms when an interval is too weak to judge (a far or slow turn needs a
longer baseline), capped at 900 ms — past ~1 s a turning part's matches decorrelate faster than
its flow grows — and shrink to 450 ms after a suspicious interval so a run accumulates fast.
Everything works on device time and the frames themselves, never on wall time, so a replay
decides exactly as the live pass did.

Unit tests (false alarms): a passer-by crossing the view, a flicker, a plain part without
texture, a waving hand, a handheld scanner whose pose is verified by the measured depths, and a
verified scanner motion beside a steadily moving blind group all stay quiet; the alarm holds the
pass and two samples with depth in range release it. `verified_scanner_motion_overrides_blind_motion`
fails with the pose proof switched off, and `the_notice_judges_only_while_the_pass_claims_to_track`
fails with the tracking gate switched off.

Mutation runs on the honest matrix: with the pose proof off, and with the tracking gate off, all
25 honest rows still stay quiet and the reproduction notices identically. Both rules stay: the
simulator's wall stands inside the depth window, so no simulated scene exercises a real room's
out-of-range background behind a hand-moved scanner, or an honest stretch where the tracker has
lost while the background keeps turning — exactly the cases the two rules guard.

## 3. The pipeline

`PipelineOptions::still_background` (default false) plus `still_background_default(config)`:
turntable, Color or Feature, **Full-field HD only**. The app sets the option for new passes and
records it in the capture settings; a session from before the rule has no entry and replays as it
was made. The pipeline re-checks the default, so a recorded `true` on a mode the rule does not
cover (Hybrid HD, marker modes, handheld) runs nothing.

**Why Full-field HD only.** Hybrid HD's depth comes from host stereo inside the same depth
window, so a part outside the window and a textureless part inside it both leave the moving
matches without depth. Measured on the simulator, the two signatures are identical interval by
interval (moved, blind majority, unexplained, coherent, while the pass claims to track); any rule
that alarms on the first false-alarms on the second. Full-field HD's structured light measures a
textureless part inside the window, so there the signature is sound. Hybrid HD turntable passes
with the part out of range are therefore **not noticed** — a stated limit, section 6.

On the alarm the pipeline discards the keyframes stored since the last honest interval
(`Tracker::set_discarded_many`, restorable in the Browser), sets the status to Lost with
`TrackingStatus::out_of_range` (the measured distance of the moving surface, when the depth image
still reaches it), and holds the pass: while held, nothing is registered or fused and every frame
returns Lost. The pass releases after two samples in a row whose moved matches mostly have depth
in range again.

## 4. The app

Wired like `wide_dots`: `WorkerConfig::still_background`, the capture record setting, replay
(missing = false) and Track Again defaults. The viewport alert and the status line say what to
do: "Only the background is in range · move the scanner nearer or farther", and with the
measured distance when known "move the scanner back (the part is 150 mm away)" (too near) or
"move the scanner nearer (the part is … mm away)" (too far). One toast names how many frames
were taken out and where to restore them: "N frames showed only the background and were taken
out of the pass. Restore them in the Browser (right-click a frame)." `ScanUpdate` carries the
discarded keyframe ids, carried over a full channel like the other fields. Two app tests pin the
wiring: `a_session_replays_with_the_still_background_notice_it_ran_with_and_an_old_one_off` (a
session without the setting replays with the notice off, as it was made) and
`the_still_background_notice_marks_its_keyframes_discarded_and_says_so` (the update marks exactly
the notice's keyframes discarded and shows the toast).

## 5. False alarms and cost

False alarms, measured on the simulator (`honest_scenes_stay_quiet`, ignored): nine honest
scenes — turning at 1 and 4 degrees a frame, stop-and-go, uneven speed, still at the start, a
plain part without texture, background clutter, the scanner swayed by hand, markers on the
table — each with the notice off and on, Color and Feature, two noise seeds, Full-field HD (plus
Hybrid HD rows pinning that the gate refuses it). After the review the matrix runs **without the
seeded missing frames** (a burst of them costs the tracker its lock for reasons the notice is not
about) and checks its own evidence: **25 rows, zero alarms, and every row identical with the
notice off and on — tracked/wrong/lost counts and the median pose error against the truth**.
8 of the 25 baselines track right (median error 0.16-1.05 deg, within one frame of lag) and stay
bit-identical; the other 17 already track wrong with the notice **off** (median 9.7-119.7 deg: the
simulator's tracker follows the still background on the smooth-vase scenes even with the part in
range — a pre-existing fragility this notice does not cover, because the moving matches there have
depth in range and are not blind), and those rows too show identical counts off/on: the notice
never alters a pass it does not alarm on. The test asserts at least 6 right baselines, so the quiet
evidence cannot be vacuous. The unit tests cover a passer-by, a flicker, a plain part, a waving
hand and a pose-verified handheld scanner.

Tracking benchmark (`tools/eval/track.sh`, full set, seed 1, 39 cases, 4 jobs; run on this branch
after the review fixes, notice on = built with `--cfg still_background`, which sets the option on
every case the gate applies to, against the same code built without it): **all 39 cases have
exactly the same quality numbers** (`tools/eval/track_compare.py`: nothing worse, nothing better,
no limit crossed, exit 0) — the benchmark's scenes all keep the part inside the depth range, so
the notice never fires and no tracked frame is lost that was right before. (The compare tool's
time-per-frame ratio, median 0.99, is not comparable at 4 jobs and is not quoted as a cost
measure; the cost below is.)

Cost (`cost_per_frame`, ignored, serial, best of 3, 4 cores, release; rerun on this branch after
the review fixes, idle machine): the detector averages **0.27 ms per frame** on an honest pass and
**0.89 ms per frame** in the busiest case (the alarm scene, shortest sampling gap, held stretch) —
under the 1 ms budget in both, unchanged by the gap fix (finding 3), which only densifies sampling
on fast turns. At pipeline level the difference between the notice off and on on an honest pass is
0.15 ms/f against a ~31.5 ms/f pass (31.46 off, 31.61 on). The held stretch originally sampled at
the shortest gap and cost 1.26 ms/f; sampling it at 450 ms brought it under budget.

## 6. Limits

- **Hybrid HD is not covered.** Its host stereo works inside the same depth window, so a part
  outside the window and a textureless part inside it leave identical signatures (measured
  interval by interval: moved, blind majority, unexplained, coherent, while tracking). Any rule
  that alarms on the first false-alarms on the second, so the gate refuses Hybrid HD. A Hybrid
  HD turntable pass with the part out of range still follows the still background unnoticed.
- One near-vase Color seed (of 3) is not noticed: its tracker loses before three suspicious
  intervals accumulate, and the notice judges only while the pass claims to track.
- The notice judges only while the pass claims to track (Tracking/Slow). A pass that already
  says Lost gets no notice and no distance hint.
- A handheld pass whose scanner motion is verified by measured depths reads as honest even if a
  part also turns outside the range — the pose proof cannot see blind matches. Turntable passes
  (scanner still) are the case this notice covers.
- The IR path (a pass without colour) is implemented but not exercised on the simulator: the
  simulator's IR shows no print on the part.
- The live view during the hold still shows the points fused before the alarm (the layer is
  append-only); the finished pass takes the rebuilt model without them, and the toast says how
  many frames were taken out and where to restore them.
- A smooth part with depth that Feature cannot follow is out of scope (a different problem).
- **A steadily moving background behind a still, correctly tracked part alarms the same as the
  part itself out of range** (review finding 4, pinned by
  `a_scrolling_blind_group_alarms_whether_it_is_the_part_or_what_is_behind_it`): still in-range
  matches never enter the moved set, so they cannot prove honesty, and picture and depth alone
  cannot separate "the part is out of range" from "something moves behind it" — the same stream
  alarms whether the moving blind group is the part (750 mm) or a screen behind it (1500 mm) once
  its matched subset changes, stays quiet with the moving group in range, and a perfect steady
  translation is caught by the walker heuristic instead. A fix needs the turntable region (is the
  moving group inside the part's volume?) — not built.
- **The far vase at 4 degrees a frame after a still stretch is not noticed on some noise seeds**
  (review finding 3, partly fixed): the suspicious run is misread as a passer-by — the centroid of
  the sparse, changing match set shifts along the flow past the walker limit (22.0 px against
  17.9 px at the would-be alarm) — and the tracker keeps following the background there. Fix
  direction: per-pair consistency or an extent-aware walker test, to be measured on real
  passer-by scenes first.
- Found on the way, not fixed (out of scope): two concurrent Hybrid HD passes in one process
  panic on the host stereo matcher's thread-local (`RefCell already borrowed`,
  `scancraft-hybrid/src/lib.rs`); the tests serialize Hybrid passes with a lock.


## After the review

Reviewed by a fresh agent (findings 1-7, branch `agent/j-20261229-223955-e894`). Each finding was
checked in the code; what held is fixed here with a test that fails without the fix, what does not
hold is explained. Numbers are from this branch unless said otherwise.

**1. "Hybrid HD is switched off, so half of the brief is not done" (high) — checked, the gate stays.**
With the gate lifted in a scratch copy the notice does fire on Hybrid HD alarm scenes (near vase and
near box 2-3 of 3 seeds, far box 3 of 3 at every speed, far vase 3 of 3 at 0.5 deg, 2-3 of 3 at
1 deg, 0 of 3 at 4 deg) — but it also false-alarms on honest Hybrid HD scenes: 16 of 44 honest rows
alarmed, and the reviewer reproduced an alarm at frame 10 on a pass that tracked right. Hybrid HD's
host stereo leaves a textureless part inside the window without depth, the same signature as a part
outside it (section 3), so enabling the notice there would break the brief's zero-false-alarm
requirement. The reviewer's "the five real recordings are probably Hybrid HD" is an inference — the
source report does not name their mode. Hybrid HD stays refused and the limit stays stated
(section 6).

**2. "After a too-near alarm the pass never scans again, silently" (high) — fixed.**
The release now restarts what was built around the wrong scene: when the hold releases and every
stored keyframe is discarded, the pipeline calls `DepthSource::restart_region_search()` (the
turntable filter clears its region, pools and retry state) and restarts the pose estimator
(`crates/scancraft-pipeline/src/lib.rs`, `turntable.rs`). Test
`the_pass_scans_again_when_the_part_comes_back_into_range`: the part stands out of range for 40
frames, then inside it — near box noticed at frame 13, then 81 frames tracked again and 26 137
points fused (before the fix: 120 frames Idle, 0 points); far box noticed at 20, 81 frames tracked,
102 532 points. With the reset switched off the test fails (near box: 0 frames tracked again, 0
points). With keyframes kept the region is still the right one and nothing changes.

**3. "Never noticed at 4 deg a frame after a still start, or with the far vase" (medium) — partly fixed.**
The sampling gap grew to 900 ms over neutral intervals because the still background kept the
absolute match count up while the turning part decorrelated unseen. The gap now stays at the short
150 ms when half or fewer of the previous sample's features still match (`last_low_match_rate`,
`still_background.rs`). Fixed and pinned by
`the_notice_catches_a_fast_turn_and_a_turn_after_a_still_start` (fails without the rule) and
`a_collapsed_match_rate_keeps_the_gap_short`: far vase at 4 deg from the first frame noticed (was
0 of 10 passes); far box still-then-4 deg noticed in all 6 runs (frames 62-64); far vase
still-then-1/2 deg noticed in all runs; the near scenes after a still stretch are noticed or stop
tracking wrong on their own (the test's bound is wrong <= 20 frames, 14 observed). **Not fixed:** the far vase at 4 deg after a
still stretch on some noise seeds — the suspicious run is misread as a passer-by (`is_walker`: the
centroid of the sparse, changing match set shifts 22.0 px along the flow against a 17.9 px limit at
the would-be alarm) and the tracker keeps following the background there. Fix direction (per-pair
consistency or an extent-aware walker test) needs measuring on real passer-by scenes first; listed
in section 6 and open-issues 4.29.

**4. "False alarm: still turntable, something moving steadily behind it" (medium) — holds, documented as a limit.**
Picture and depth cannot separate "the part is out of range" from "something moves behind the part":
still in-range matches never enter the moved set, so they cannot prove honesty. Pinned by the unit
test `a_scrolling_blind_group_alarms_whether_it_is_the_part_or_what_is_behind_it`: the same stream
alarms whether the steadily moving blind group is the part (750 mm) or a screen behind it
(1500 mm) once its matched subset changes (a real scroll wraps); the same scroll with the moving
group in range (400 mm) stays quiet; a perfect steady translation is caught by the walker heuristic
instead. The reviewer's quiet probes (a person crossing, a hand reaching in, the same screen while
the box turns) match the existing unit tests. A real fix needs the turntable region (is the moving
group inside the part's volume?) — not built, listed in section 6.

**5. "The honest-scene evidence does not show what it claims" (medium) — the test is fixed.**
`honest_scenes_stay_quiet` now runs without the seeded missing frames (they cost the tracker its
lock for reasons the notice is not about), asserts no alarm AND identical counts and median pose
error off/on on every row, and asserts at least 6 rows whose baseline tracks right (median error
within one frame of lag). Result: **25 rows, zero alarms, zero changed rows; 8 right baselines
(median 0.16-1.05 deg), 17 wrong baselines (9.7-119.7 deg — the simulator's tracker follows the
still background on the smooth-vase scenes with the notice off too, a pre-existing fragility; those
rows still show identical counts off/on)**. The reviewer's `vase_box_mm` suggestion was measured
and is worse on this harness (median 2.68 deg against 0.75 deg on the same scene) — not adopted.
The tracking benchmark off against on, run on this branch after the fixes (full set, seed 1, 39
cases, 4 jobs): **all 39 cases exactly the same quality numbers, no limit crossed**
(`tools/eval/track_compare.py` exit 0) — the earlier write-up claimed this run had happened; it had
not, and this run is the evidence.

**6. "Track Again says nothing about the notice" (low) — fixed.**
The replay counts the frames the notice held, drains the keyframes it took out and keeps the last
named distance (`replay.rs`); `TrackResult` and the saved `TrackedAgain` (serde default, older
projects read as zero) carry them; the answer's words name them, the comparison card shows an
"Only background" row with the distance, and the pre-run card no longer says "frames you
discarded" when the session ran with the notice. Test
`track_again_says_when_the_still_background_notice_held_the_run` passes in the full app suite, and
fails without the fix: with the replay's counting disabled the test fails at "the new run must
count the frames the notice held as out of range" (mutation run on this branch, restored after).

**7. "Write-up incomplete" (low) — fixed with this section**, the checklist above, open-issues
4.29 and the session log. The today-matrix over all scenes and speeds is the ignored test
`the_case_today`; the reduced matrix over both speeds and light sources is printed in section 1.

### Verification after the fixes

- `cargo test --release -j4 --no-fail-fast -p scancraft-pipeline -p scancraft-slam -- --skip discovery`: exit 0, 23 suites ok, 0 failed — includes the new unit tests (`a_collapsed_match_rate_keeps_the_gap_short`, `a_scrolling_blind_group_alarms_whether_it_is_the_part_or_what_is_behind_it`) and integration tests (`the_pass_scans_again_when_the_part_comes_back_into_range`, `the_notice_catches_a_fast_turn_and_a_turn_after_a_still_start`).
- Full app suite `cargo test --release -j4 --no-fail-fast -p scancraft -- --skip discovery`: exit 0 — main binary 1315 passed, 0 failed, 42 ignored (includes `track_again_says_when_the_still_background_notice_held_the_run`).
- `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: exit 0.
- Ignored measurements run for this section: `honest_scenes_stay_quiet` (25 rows, zero alarms, exit 0), `cost_per_frame` (0.27 / 0.89 ms/f, exit 0), the reduced matrices `the_case_summary_today` / `the_case_summary_noticed` (section 1), and the tracking benchmark off against on (full set, seed 1, 39 cases: identical quality numbers, compare exit 0).
- Mutation checks: with the release reset switched off, `the_pass_scans_again_when_the_part_comes_back_into_range` fails (near box: 0 frames tracked again, 0 points); with the match-rate gap rule removed, `the_notice_catches_a_fast_turn_and_a_turn_after_a_still_start` and `a_collapsed_match_rate_keeps_the_gap_short` fail.
