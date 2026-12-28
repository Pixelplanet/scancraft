# Capture states: seven faults of the capture / worker / job handling (2026-12-28)

Review findings F1, F2, F3, F6, F8, F9, F10 (+ one line for F11) in `apps/scancraft`, fixed
each with a test seen failing on the old code first. Scope: `worker.rs`, `model.rs`,
`scanner_buttons.rs`, `ui_dock.rs`, `dev.rs`, the named functions of `app.rs`, the ribbon
Pause/Resume entry of `ui_shell.rs`.

- [x] A1 (F1): a worker of another tab ends the running capture — capture token
- [ ] A2 (F2): Continue Pass starts while the old worker still finishes the pass — STILL_FINISHING
- [ ] A3 (F3): the window freezes on Resume while frames are rebuilt — resume_asked
- [ ] A4 (F8 + one line for F11): the app is free before all restored passes have arrived — ResyncedAll
- [ ] A5 (F10): a late preview start turns the preview state on again — preview token
- [ ] A6 (F9, N1): the capture uses another marker map than the one it was started with
- [ ] A7 (F6 b and c): cards and tools stay open into a capture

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

Test: <to be filled in>

## A3 (F3): window freeze on Resume while frames are rebuilt

Test: <to be filled in>

## A4 (F8, F11): one result for all restored passes

Test: <to be filled in>

## A5 (F10): a late PreviewStarted turns the preview on again

Test: <to be filled in>

## A6 (F9, N1): the capture's marker map is fixed at the start

Test: <to be filled in>

## A7 (F6 b, c): tools and cards close when a capture starts

Test: <to be filled in>
