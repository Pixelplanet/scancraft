# Capture states: seven faults of the capture / worker / job handling (2026-12-28)

Review findings F1, F2, F3, F6, F8, F9, F10 (+ one line for F11) in `apps/scancraft`, fixed
each with a test seen failing on the old code first. Scope: `worker.rs`, `model.rs`,
`scanner_buttons.rs`, `ui_dock.rs`, `dev.rs`, the named functions of `app.rs`, the ribbon
Pause/Resume entry of `ui_shell.rs`.

- [x] A1 (F1): a worker of another tab ends the running capture — capture token
- [x] A2 (F2): Continue Pass starts while the old worker still finishes the pass — STILL_FINISHING
- [x] A3 (F3): the window freezes on Resume while frames are rebuilt — resume_asked
- [x] A4 (F8 + one line for F11): the app is free before all restored passes have arrived — ResyncedAll
- [x] A5 (F10): a late preview start turns the preview state on again — preview token
- [x] A6 (F9, N1): the capture uses another marker map than the one it was started with
- [x] A7 (F6 b and c): cards and tools stay open into a capture

## A1 (F1): a worker of another tab ends the running capture

Fix: an app-wide `capture_token` counter (not swapped by `swap_project`) and `active_capture`;
`ScanWorkerEnded { token, pass, reason }` replaces the segment comparison and its marker map
special case; the handler ends the capture only on a token match while Running/Paused;
`finish_capture` clears the token. `active_segment` stays (`object_capture_ends` uses it), and
`refresh_pending_final(Some(pass))` still runs on every worker end. The `ScanWorkers` doc comment
now says tab switching is not held while a worker drains.

Test: `a_worker_of_another_tab_does_not_end_the_running_capture` (app.rs) — tab 1 stops a capture
while the test holds the pass's tracker lock (the worker cannot end), tab 2 starts a capture with
the same pass id 1, the lock is released and the first worker ends. On the old code the handler
matched pass 1 / segment 0 and ended tab 2's capture ("Capture ended: the scanner stopped sending
frames", capture Idle instead of Running); with the token it stays Running. The worker.rs unit
test `a_panicking_worker_still_ends_its_registry_entry_and_tells_the_app` was adapted to the new
event fields. Still passing: `a_stream_that_ends_by_itself_ends_the_capture_with_an_error_and_keeps_the_pass`
and `a_marker_map_capture_whose_stream_ends_is_finished_and_the_scanner_stopped` (a stream that
dies by itself still ends its capture, marker map captures included, and sends the scanner stop).

## A2 (F2): Continue Pass while the old worker still finishes

Fix: `continue_refusal` returns `STILL_FINISHING` ("The last capture is still being finished: try
again in a moment") right after the `result_first` check when `unfinished(id)`; `repaint_after`
returns `STREAM_WATCHDOG` while `pending_final` is not empty, so the window keeps drawing and
Continue re-enables itself without input; `step_gate_holds` lets the script steps `continue` and
`strip` wait while `pending_final` is not empty. New Pass after Stop, saving through
`ScanWorkers::wait` and the "Wait for the capture to stop" text while Stopping are unchanged;
`repaint_after` is still `None` in a really idle app.

Tests: `a_continue_is_refused_while_the_pass_is_still_being_finished` — after a finished capture
`scan_workers.begin(id)` makes `continue_refusal(id)` return STILL_FINISHING and `continue_scan`
leave the capture Idle; after `scan_workers.end(id)` the refusal is `None`. On the old code the
refusal was `None` and Continue started. `a_pending_final_keeps_the_window_drawing` — an entry in
`pending_final` makes `repaint_after()` return Some; on the old code it was `None`. Three tests
that continued right after Idle now call `settle_capture` first:
`stream_starts_show_what_the_scanner_is_being_prepared_for`,
`continue_pass_merges_the_capture_map_into_the_pass_marker_list` and
`a_continue_pressed_while_the_capture_is_stopping_is_refused_with_a_clear_reason`; all pass.

## A3 (F3): window freeze on Resume while frames are rebuilt

Fix (commit `1ccf8b92`, verified and documented here): `toggle_pause` refuses a resume while
`busy` is set — a job holds the pass's tracker then, and the Paused arm's `tracker.lock()` would
stand the window still until the job ends — with the warning "Another operation is running:
resume when it is done". A resume that goes out sets `resume_asked`; `can_edit_frames` is false
while it is set, so no discard job can take the tracker between the click and the scanner's
answer. `resume_asked` clears in the Paused arm, the ScanFailed arm, `stop_scan` and
`finish_capture`. Both Resume buttons (the ribbon entry in `ui_shell.rs`, `capture_controls` in
`ui_dock.rs`) are greyed with "Another operation is running" while a job runs; Pause and Stop
stay enabled, and the scanner's Play and Space still stop a paused capture (both call
`stop_scan`, not `toggle_pause`, so the job refuses nothing). The Paused arm's comment no longer
says nothing holds the tracker while paused, and `note_pause` still runs on every resume.

Tests: `a_resume_waits_for_a_job_holding_the_tracker` — paused, a helper thread holds the
tracker, `set_frame_discarded` starts the job, `toggle_pause` says the warning and stays Paused;
after the job ends, `toggle_pause` resumes. `a_resume_asked_blocks_frame_edits_until_the_scanner_answers` —
paused, `toggle_pause` without polling makes `can_edit_frames()` false until the Paused event
arrives. Both seen failing on the old code (the fix hunks of `1ccf8b92` reverse-applied, tests
kept): "no warning: Discarding frame…" (the resume went out while the job ran) and "an edit can
start between the resume click and the event".

## A4 (F8, F11): one result for all restored passes

Fix: `spawn_frames_job` sends one `JobResult::ResyncedAll(Vec<JobResult>)` instead of one result
per pass, so `poll_jobs` sets `busy = None` only when every pass is in. The old
Resynced/Rebuilt/Failed handling moved into `apply_frames_result`, which is called for the
single-pass results and for every entry of the batch; a failed tracker says its error and leaves
the other entries alone. Its Failed case goes through `failed_job_result`, the body of
`poll_jobs`' own Failed arm (moved out unchanged), so a failed entry behaves exactly as it did
when it arrived on its own. `ResyncedAll` is classified like `Resynced`: `changes_geometry`'s
positive list does not count it, so no undo snapshot is taken. When a pass's points were
replaced, `solid_picking` is cleared too (F11): a Make Solid click during the job read the old
points, and the reset happens before the job. The status message after undo and redo,
`on_resynced` for passes without new points and the single-pass `Rebuilt` job are unchanged.

Test: `a_frames_job_reports_all_its_passes_before_the_app_is_free` — ten passes with a sentinel
surface and an empty tracker each, one frames job over all of them; poll until `busy` is None,
then no result may be queued and all ten passes must show the tracker's (empty) surface. The
job channel is swapped for one that holds a single result first: the job's sender then blocks
after its first result until the app takes it, which forces the race window the way a held lock
does (with the production channel of 8 the old code failed only 6 of 10 runs, the drain
outrunning the blocked sender's wake-up). Seen failing on the old code 10 of 10 runs: "a result
was still queued after the app was free" (the first result had set `busy = None` while nine
were still unsent). The receiver is put away before the asserts so a sender still blocked on
the old code cannot hang the runtime at the end of the test. On the new code 10 of 10 runs pass.

## A5 (F10): a late PreviewStarted turns the preview on again

Fix: `PreviewStarted` / `PreviewFailed` carry the token `begin_stream` returned, and
`preview_token` is set in `start_preview` and cleared in `stop_preview_state`. Both arms of
`poll_device_events` ignore an event with another token as their very first step — before
`end_stream`, before `preview_starting = false` and before `preview_auto` is taken — so a start
that was stopped or replaced before its event arrived changes nothing. The pending stop still
reaches the scanner (the stop task is spawned by `stop_preview` regardless of the event), a
capture started over a starting preview still works, and the automatic preview after a connect
still starts.

Test: `a_late_preview_started_event_does_not_turn_the_preview_on_again` — the connect's
automatic preview start is held at a gate (`GatedPreviewStart`, a wrapper whose `start_preview`
waits on a lock the test holds across the connect), so its `PreviewStarted` cannot arrive before
the test opens the gate; the event then queues up while nobody polls (`dev_rx` fills), the
preview is stopped, and the queue is polled: `previewing` stays false, no "Live preview ended"
appears over the following polls, and the stop completes (`preview_stop_completed` reaches
`preview_stop_generation`). The gate is the held lock for this race: without it the start could
deliver its event in the same drain as the Connected event under load, and the test flaked
1 in 17 runs (fixed in `18081c08`). Seen failing on the old code: "a late PreviewStarted turned
the preview on again" (the queued event set `previewing` again for the stream being stopped).

## A6 (F9, N1): the capture's marker map is fixed at the start

Fix: `begin_capture` stores `marker_map_for_capture(&config)` in `capture_marker_map` after the
last refusal, and the new-pass branch of ScanStarted takes it from there instead of reading the
library again. The field is cleared on ScanFailed, in `stop_scan` and in `finish_capture`. A
continued pass keeps `pass.meta.marker_map`, and a marker map capture gets none
(`marker_map_for_capture` returns None while capturing). `question_open` (scanner_buttons.rs)
returns "Close Settings first" when the Settings window is open — it is not a modal, so the mouse
could reach Start Capture behind it — so the scanner's Play starts no capture there; the stop
path does not ask `play_refusal`, so Play still stops a running capture while Settings is open.

Tests: `a_capture_keeps_the_marker_map_it_was_started_with_when_the_library_folder_changes` and
`a_capture_keeps_the_marker_map_it_was_started_with_when_another_map_is_chosen` — a Global
Marker capture with map A chosen, the start task held 300 ms (`start_delay`, so the change
happens while the capture is Starting without leaving the test to chance), then the library
folder swapped for an empty one / map B chosen; the pass has map A in both.
`a_scanner_play_behind_the_settings_window_starts_no_capture` — Settings open, Play pressed: no
capture starts and the toast says "Close Settings first"; a capture started directly is still
stopped by Play. Seen failing on the old code: "the pass tracks against another map than the
start was asked with" (the pass got no map after the folder swap), "the pass tracks against the
map chosen meanwhile" (it got map B), and "a capture started behind the Settings window:
Starting capture…" (Play started one).

## A7 (F6 b, c): tools and cards close when a capture starts

Fix: in `begin_capture`, after the last refusal and before `stop_preview_state`, `track_again`
and `check_pass` are dropped (neither can be running or waiting for a decision there — waiting
results refused the start above) and `close_tool()` runs when the open tool is not Save Project
or Export. Those two cards stay open; the match is explicit because `Tool::is_file` covers only
Save Project and its other callers depend on that. The live object picture and its choice live
in `ai_object.scan`, which `close_tool` does not touch, and an AI Object job implies `busy`, so
it refused the start earlier. A refused start closes nothing.

Test: `a_capture_start_closes_tool_cards_and_idle_result_cards` — with Point Pairs open and,
in a second case, with an idle Track Again card (no run, no proposal), `start_scan` leaves both
`None`; a running Track Again card refuses the start and stays (the refusal case uses a running
card — a waiting proposal is not constructible without a run; waiting-result refusals go through
the same `track_again_holds_capture` / `result_first` path and are covered by the existing
track_again tests); the Save Project and Export cards stay open into the capture. Seen failing
on the old code: "the tool card stayed open into the capture" (and the idle Track Again card
stayed too).

## Verification

- Every item's test was run against the old code (the item's fix hunks reverse-applied on the
  pre-item tree) and failed there with the message quoted in its section, then passed with the
  fix. A5's test was hardened after a load flake (commit `18081c08`): a gated preview start
  holds the event back deterministically instead of relying on timing; it still fails on the old
  code and passed 10/10 under CPU load.
- Full app suite on the final tree (all seven items):
  `cargo test --release -j4 -p scancraft -- --skip discovery` — **1213 passed, 0 failed,
  41 ignored** (1476 s), plus `e2e_pipeline_test` 1 passed. No scanner, no Windows window here.
- `cargo check -p scancraft --tests` and
  `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` both exit 0 on the final tree.
- Commits: `2895b10a` A1, `69215138` A2, `4e08bab3` A3 (WIP `1ccf8b92` verified),
  `961d3926` A4, `de30bf79` A5, `18081c08` A5 test hardening, `6f75684d` A6, and this A7 commit.
