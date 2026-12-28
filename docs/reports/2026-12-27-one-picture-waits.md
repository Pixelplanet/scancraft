# One picture may wait for the live AI mask (2026-12-27)

Status: done, on branch `agent/j-20261227-202525-3ff0`. Short and in plain English.

Brief: the live AI mask dropped a picture that arrived while the AI was busy
(`apps/scancraft/src/live_ai.rs`, `sync_channel(0)` + `try_send`). Now ONE picture may wait, but
only while the AI keeps up with the scanner. Basis: `docs/reports/2026-12-27-ai-speed.md`
sections 3 and 6 (a picture every 47 ms, the AI needs 48 and 33 ms in turns, 42 on average, about
20 % of the pictures get no mask of their own).

## Checklist

- [x] 1. One picture may wait for the AI; the AI takes it as soon as it is free, without the next call from the scan worker; never more than one.
- [x] 2. Only while the AI keeps up: smoothed measured time per picture against the smoothed measured distance between pictures, first pictures after loading left out; not keeping up = exactly today's behaviour; two different limits against flapping; limits written down below.
- [x] 3. A second picture while one waits: keep the older or take the newer, decided by reasoning and by the test of point 6, written down below.
- [x] 4. Nothing else gets worse: click/box/reset never lost, never on the wrong picture, never twice; a new lock (epoch) makes a waiting picture of the old one worthless; Stop, Pause, a finished pass, AI Object off, a lost AI thread and a panic in the model leave no waiting picture behind and never hang; a runner dropped with a picture handed over lets the helper run that picture once before it exits, so a click survives a preview restart; answers stay in picture order; lockstep (tests, replay) unchanged; the reply channel no longer drops a second reply.
- [x] 5. The record counts the pictures that waited (new optional field beside `frames_skipped_busy` in capture.json, old files load unchanged); a replay of a recorded pass still gives the recorded result.
- [x] 6. Tests without a graphics card, stand-in model whose times the test controls, no real-time dependence (channels / test clock, no sleeps): 48/33 ms in turns at one picture every 47 ms (before: some lost, after: none); a 120 ms AI behaves exactly as today and its masks are not older; a speed that changes fast -> slow -> fast; every point of 4; each new test shown to fail without the change.
- [x] 7. This report finished (what changed, limits and why, before/after table from the simulated times, what was not tried), section 6 of the speed report updated (one line), a session line added to AGENTS.md.
- [x] Final checks: `cargo test --release -p scancraft -- --skip discovery` all green (1175 passed, 0 failed, 41 ignored, exit 0), and `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0.

## What changed

`apps/scancraft/src/live_ai.rs`:

- The jobs channel is replaced by a **slot** (mutex + condition variable) that holds **at most one
  picture**. The helper thread takes a waiting picture the moment it is free, without a new call
  from the scan worker. A picture handed over while the helper waits goes through the same slot, so
  there is only ever one picture between the worker and the AI.
- **Only while the AI keeps up** (the `Pace` below). Not keeping up is exactly today's behaviour:
  the picture is counted in `frames_skipped_busy` and lost; there is no queue.
- **A second picture while one waits takes its place** (the newer wins); the older is counted as
  skipped. Reasoning: a waiting picture's mask already comes up to one AI time later than today;
  keeping the older picture would make every following mask older still, which is why the queue was
  removed. The AI keeps working on the newest picture, as it always did. The mask wait line
  (`mask_wait.rs`) settles a frame from the answers before and after it, so nothing strands. Test:
  `a_newer_picture_takes_the_place_of_a_waiting_one`.
- **Clicks, boxes and resets go exactly as before**: through only while the helper waits for a
  picture, otherwise back to travel with the next one. They never wait in the slot, so a new lock
  never finds a waiting picture of the old one in the slot. A waiting picture of the old lock may
  still run, but its answer is worthless once the new lock is through: the epoch drops it and the
  old masks are cleared. Tests: `a_click_while_the_ai_is_busy_is_not_lost_and_lands_on_its_own_picture`,
  `a_new_lock_makes_the_waiting_pictures_answer_worthless`, `a_reset_makes_a_waiting_picture_worthless`.
- A waiting picture is **dropped** (and counted) when it becomes worthless: a reset, a pause, AI
  Object off, or the pace turning to "not keeping up". `worker.rs` calls `drop_waiting` on a pause
  and before the summary is taken; a guard on the helper thread closes the slot on any exit (also a
  panic), so the worker's sends fail instead of piling up, and nothing hangs. When the runner itself
  is dropped (the stream ends, a preview restarts), the slot is only **closed**: the helper takes a
  waiting picture before it looks at the closed flag, so it still runs that one picture once and
  then exits, its answer dying with the runner. Destroying the picture at the drop instead lost
  clicks (see the next section). Tests: `switching_ai_object_off_drops_the_waiting_picture`,
  `a_panic_in_the_model_leaves_no_waiting_picture_and_never_hangs`,
  `stopping_the_stream_lets_the_helper_run_the_handed_over_picture_and_exit`,
  `a_click_handed_over_survives_its_runner_being_dropped`,
  `dropping_the_waiting_picture_counts_it_once` (the pause and stream-end mechanism).
- The **reply channel holds two answers** instead of one: with a waiting picture the AI can finish
  two between two calls of the scan worker (the picture in work and the one that waited), and today
  the second was dropped. At most two can pile up, so none is dropped now. The tests assert that
  every picture is either segmented or counted as skipped exactly once, so a dropped reply would
  break the count.
- The order of answers stays the order of pictures (one slot, taken in order; asserted in the
  tests). Lockstep (tests, replay) is unchanged: it hands the picture over and waits until the
  helper has taken it, as the old blocking send did; the lockstep and replay tests are green.

`crates/scancraft-io/src/capture.rs`: `LiveAiSummary.frames_waited` (optional, omitted when none
waited) beside `frames_skipped_busy`; old records load unchanged (test in `scancraft-io`).

One deliberate side effect, written down honestly: handing a picture over while the AI is idle no
longer has the old rendezvous race (a picture arriving in the microseconds between the helper
deciding to wait and actually blocking was dropped before; now it is handed over). While the AI is
busy and not keeping up, the behaviour is exactly today's.

## The limits, and why

Measured per picture, both smoothed as the mean of the last 8 (`PACE_WINDOW = 8`):

- **AI time per picture**: the `total_ms` the model reports in each answer. Times <= 0 are ignored
  (a stand-in reports 0). The first 3 answers after loading are left out (`PACE_WARMUP_PICTURES =
  3`: the model warms up after loading).
- **Distance between pictures**: the deltas of the device timestamps of the pictures that arrive
  with a colour image.

Waiting **starts** when the smoothed AI time is at most **90 %** of the smoothed picture distance
(`PACE_ENTER_SHARE = 0.9`), with at least 4 samples of each (`PACE_MIN_SAMPLES = 4`). Why 90 %: a
waiting picture's mask comes up to one AI time later, so the average must clearly fit. 48/33 ms at
one picture every 47 ms averages 40.5 ms, 14 % under 47, and qualifies.

Waiting **stops** when the smoothed AI time reaches **100 %** of the picture distance
(`PACE_EXIT_SHARE = 1.0`): the average no longer fits, and a waiting picture would only make every
mask older (why the queue was removed). Between the two limits the state stays as it is, so a value
hovering at the edge cannot flap from picture to picture. Before anything is measured, waiting is
off (conservative start); with no timestamps there are no gap samples and waiting stays off.

## Before / after, from the simulated times

Stand-in model, no graphics card, pictures driven on a simulated clock (tests in
`apps/scancraft/src/live_ai_wait.rs`). "Before" is the same drive with waiting switched off
(`set_force_no_wait`), which is today's code path; the 120 ms row also compares the two directly.

| Scenario | Before (today) | After (this change) |
| --- | --- | --- |
| AI 48/33 ms in turns, one picture every 47 ms, 40 pictures | 13 of 40 lost (33 %): pictures 2, 5, 8, 11, 14, ... | 4 lost (2, 5, 8, 11), all in the first 11 pictures while the pace learns; none after; 14 pictures waited and were segmented |
| AI 120 ms, one picture every 47 ms, 30 pictures | 20 of 30 lost | identical: same pictures taken and lost, same newest mask after every picture (not older), 0 waited, the pace never allowed waiting |
| fast 33 ms -> slow 120 ms -> fast 33 ms, 44 pictures | every picture that arrived while the AI was busy was lost | the decision changed 3 times in 44 pictures (no flapping): waiting on early, off in the slow phase, on again at the end; 11 lost, all in the slow phase; 2 waited |

## The tests, and how they fail without the change

`apps/scancraft/src/live_ai_wait.rs` (13 tests): a stand-in model whose per-call times the test
scripts and whose busyness the test controls by releasing each call over a channel; pictures are
driven on a simulated clock. No sleeps, no real-time dependence; the only timeouts are deadlock
detectors (60 s) that never fire in a passing run.

Without the change (base commit `da3d3f8f`, own worktree):

- The test file does not compile there: `unresolved import crate::live_ai::HelperEvent`, no method
  `set_force_no_wait` / `set_idle_signal` / `set_exit_signal` / `pace_allowed` /
  `waiting_device_index`, no field `frames_waited` on `LiveAiSummary` (cargo check exit 101).
- Behaviourally, the same drive with the same file on both commits
  (`live_ai_wait_demo.rs`, base APIs only, not shipped): on the base commit it FAILS —
  `demo: picture 27 arrived while the AI was busy; segmented pictures: [2, 4, 5, 7, 8, 10, 11, 13,
  14, 16, 17, 19, 20, 22, 23, 25, 26]` then `picture 27 arrived while the AI was busy and never got
  a mask`; on the branch it PASSES — `demo: picture 25 arrived while the AI was busy; segmented
  pictures: [2, 4, 5, 7, 8, 10, 11, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25]` (picture 25
  is in the list). The demo drive resolves the old channel's handover race with channel timeouts,
  which is why it is not part of the shipped tests.

## A stall found in the app tests, root-caused and fixed

The first full-suite runs after the change failed intermittently in
`only_object_tests::start_closes_the_large_picture_and_the_capture_keeps_the_object` and
`not_the_object_ends_with_the_object`: the pump "the object to be found" never saw the tracking
phase for its 120 s limit. Standalone runs of the branch binary stalled about one run in four
(2 of 8, then 1 of 6, 1 of 2, 1 of 1 in four sampling rounds); the base binary never stalled
(13 of 13). This was **not** machine load and **not** pre-existing flakiness.

Root cause, proven by tracing a stalled run (temporary prints, since reverted): opening the large
picture restarts the preview. The old preview worker gets one last frame, takes the queued click
from the shared pending list and hands it to its own slot; its task then ends and its runner is
dropped. The first version of the drop destroyed the picture waiting in the slot before the helper
took it, so the click never reached the AI. The next runner's pictures all came back without a mask
(the shared session never locked; in the traced run 1817 of 1817 answers were "nothing to do") and
the phase stayed at "click the object" for ever. The old rendezvous channel could not lose the
click this way: once `try_send` returned Ok the helper had the job and ran it even when the runner
was dropped right after, and the lock survived in the shared session.

Fix (commit `64329d2e`): dropping a runner now only closes the slot. The helper takes a waiting
picture before it looks at the closed flag, so it still runs the handed-over picture once and then
exits, its answer dying with the runner — the same semantics the rendezvous channel had. Explicit
drops (pause, reset, AI Object off, before the summary) are unchanged. Two tests pin it:
`stopping_the_stream_lets_the_helper_run_the_handed_over_picture_and_exit` (the handed-over picture
is run once after the drop) and `a_click_handed_over_survives_its_runner_being_dropped` (two runners
share one state; the first is dropped right after handing a click over; the click must still reach
the AI and the second runner must get masks).

Checked against the old code (Drop hunk reverted, rebuilt): the first test **fails** — "the
handed-over picture never reached the AI". The second passes there too: in the tight test loop the
helper wins the handover race before the drop, so it does not discriminate; its evidence is the
app-level stall rate below and the traced root cause, not a red test.

After the fix: 20 of 20 and 10 of 10 standalone runs of the two tests pass (before: about 3 of 4),
the `only_object` module passes 32 of 32, and `live_ai_wait` passes 13 of 13.

## Final verification (all on the committed branch)

- `cargo test --release -p scancraft -- --skip discovery`: **1175 passed, 0 failed, 41 ignored**,
  exit 0 (1220 s). This includes the 13 `live_ai_wait` tests and the 32 `only_object` tests.
- `cargo test --release -p scancraft-io`: 146 passed, 0 failed, exit 0, including
  `capture::tests::live_ai_summary_round_trips_and_omits_when_none` (the `frames_waited` record).
- `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: **exit 0**. The sandbox needed
  `gcc-mingw-w64-x86-64` installed first (the zstd-sys build script compiles C for Windows); that is
  an environment fix, not a code change.
- Standalone stall rates of the two app tests that failed before the fix: 0 stalls in 20 runs and
  0 in 10 runs after it (before: 2 of 8, 1 of 6, 1 of 2, 1 of 1 in four sampling rounds).

## What was not tried

- No graphics card and no scanner here: every number above is from the stand-in model on a
  simulated clock, not from SAM 2.1 or a real scan. The limits are chosen from the speed report's
  measured 48/33/47 ms, not re-measured on hardware.
- Not clicked through in a real window.
- Pause and the end of the stream drop a waiting picture through the same `drop_waiting` the tests
  cover directly; the two one-line calls in `worker.rs` (pause site, before the summary) are not
  exercised by a worker-level test, because a non-lockstep worker run cannot be driven without real
  time.
- Replay: the record format is additive and the existing lockstep replay tests
  (`an_ai_masked_simulator_pass_records_live_masks_and_replays_identically`,
  `an_ai_masked_pass_whose_colour_came_late_replays_identically`, ...) are unchanged and green; no
  new replay of a real recording was made.
