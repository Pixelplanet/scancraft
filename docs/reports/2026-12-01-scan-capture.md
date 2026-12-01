# Scanning robustness and complete capture records (2026-12-01)

Branch `agent/j-20261201-083011-94e9`, based on `main` (`3832c2a`). Task: a real POP 4 scan session
tonight uses a release build, so start / stop / continue must never lose a pass or a frame, and a
saved project must hold the complete capture record. No scanner in the sandbox: everything here is
the simulator (`MockDevice`) and the app's headless tests.

All numbers and test results below were measured on this branch's commits (see `git log`); the
old-code checks reverted one fix at a time in the working tree (they are not commits).

## 1. What changed

### 1.1 A save can no longer miss the frame a Stop leaves in the scan worker

A Stop ends the capture from the event loop (`DeviceEvent::ScanStopped`), but the scan worker may
still be processing the frame it had already received (at most one: the interface channel closes
with the stop, which ends it after that frame). It logs that frame's row to the shared
`CaptureLog` afterwards, so the capture files the stop wrote could be one row short, and a save
right after the stop copied that short log. Until now only the tests worked around it (a
`#[cfg(test)]` worker counter and `settle_capture`, which waited for the worker and wrote the files
again).

- `worker::ScanWorkers` (new, always compiled): counts the scan workers per pass (mutex +
  condition variable) and `wait`s for a pass with a time limit.
- The worker wrapper in `ScanCraftApp` (where the test counter used to be) writes the pass's
  capture files **once more when the worker has ended**, then marks the pass's worker gone.
  `write_capture_files_now` is the same write `write_capture_files` spawns, callable inline.
- `SaveInput` carries the registry; `wait_for_recordings` (the name is kept) now first waits for
  the workers of every captured pass, then for the raw recorders to flush. Every save path (folder,
  bundle, Save All, carried saves) goes through it, because all of them call this method before
  `project::save`.
- The test-only counter and the file-rewrite in `settle_capture` are gone; `settle_capture` now
  only waits for the worker (and the existing tests keep passing, which is the regression check
  for the workaround removal).

The existing guarantees are unchanged: capture writes stay non-blocking (the 30 s heartbeat and
the stop write are background threads), crash leftovers stay replayable (the same files, written
at start / 30 s / stop / worker end), and a continued session still appends.

### 1.2 A stream that ends by itself ends the capture (device error)

When the frame channel closes without a Stop (a device error, a dropped connection, a wedged
stream), the worker ended but the app stayed in `Capture::Running` for ever over a dead stream.
The worker wrapper now sends `DeviceEvent::ScanWorkerEnded { pass, segment, reason }` when it
ends; if the capture of that pass **and that session** is still running, the app runs the normal
end path (`finish_capture`, factored out of the `ScanStopped` handler), tells the scanner to stop
as well (the stream can have closed only on the host side; a POP 4 media session left open is the
HANDOFF §3 wedge), and says `Capture ended: the scanner stopped sending frames (N points kept)`.
The pass and its capture record are kept exactly as after a stop, and a save works. The session
segment keeps a stale event of a stopped-then-continued pass from ending the new session (found by
a test: a quick Continue after Stop used to get "Capture ended" from the previous worker).
`reason` (`WorkerEndReason`) separates a closed frame channel from a worker that stopped for its
own reason (poisoned tracker lock, a scan mode it could not build, the interface dropping its
updates): the status then says `Capture ended: the scan worker stopped`, and the device is still
told to stop. The end task's cleanup is a `Drop` guard (`worker::WorkerEnded`), so a panicking
worker also frees its `ScanWorkers` entry and sends the event instead of leaving a save to wait
its whole limit and the interface "capturing" over a worker that cannot end.

### 1.3 Stop while the capture is still starting

`begin_capture` spawns a task that waits for the device lock and calls `start_scan`; `stop_scan`
spawns another that takes the same lock. Their order was not fixed, so a Stop could run before the
start and leave the stream running (the `ScanStarted` event was then ignored because the state was
`Stopping`). Now `stop_scan`, when the capture is still `Starting`, sets a flag of the current
start; the start task stops the stream it just started when the flag is set (and a start serial
makes sure it never stops a stream that a *newer* start has already taken over). `stop_scan` still
sends the one `ScanStopped`. The review found this fix inert as written (the flag was never set,
and the serial it compares was the `fetch_add` result *before* the increment, so the "no newer
start" test could never pass); both are fixed — see §5.

### 1.4 Clear status when Continue is pressed while the pass is stopping

`begin_capture` used to return silently when the app was not idle. Pressing Continue during a Stop
did nothing with no explanation; it now says "Wait for the capture to stop, then start again".

### 1.5 Simulator switches (tests only)

`MockDevice::with_frame_limit(n)`: the frame stream ends by itself after `n` frames (a device
error, with no Stop). `MockMotion::disturb_frames: Option<(u64, u64)>`: in those frames the
scanner is knocked 90 mm sideways without the IMU seeing it, so the tracker refuses those frames
and then locks on again (used for the lost-and-found test). `MockDevice::with_stream_probe(flag)`:
`start_scan` sets the flag and `stop_scan`/`disconnect` clear it, so a test can see whether a Stop
really reached the scanner (review fix). `ScanCraftApp::start_delay` (`#[cfg(test)]`): the start
task waits before it takes the device lock, which lets a test put the stop task first
deterministically.

## 2. Tests (all new; `apps/scancraft/src/app.rs`, `mod tests`)

| Test | What it proves | Fails on the old code how (checked) |
|---|---|---|
| `a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files` | Deterministic: a test holds the pass's tracker so the worker's pending frame cannot be logged; stops; waits for the stop's own write (mtime); releases; the worker logs the row and its final write brings `tracking.csv` to the same row count. | Yes, deterministic: with the worker's final write disabled, the CSV stays one row short and the equality fails. |
| `a_save_started_before_the_scan_worker_ended_waits_and_holds_every_row` | A save job does not finish while a worker of a captured pass runs (`busy` stays set), and once it ends the saved `tracking.csv` has every row. | Yes: with `ScanWorkers::wait` made a no-op, the save finishes at once and the test fails on `busy`. |
| `a_save_right_after_a_stop_holds_every_logged_frame` | Real flow: capture → Stop → Save with no settle; the saved log, the in-memory log and `capture.json`'s `processed` agree. | Timing-dependent on the old code (the old test workaround existed exactly for this failure); new code is deterministic. |
| `a_stop_right_after_start_leaves_the_scanner_idle_and_the_next_capture_works` | Six Start→Stop at once (fast frames, often while `Starting`): every one reaches Idle with no worker left; a normal capture afterwards works. | Crash/hang/capture-stuck check; the serial guard has no direct old-code failure (it closes a device-lock race). |
| `a_stop_while_the_capture_is_still_starting_stops_the_stream_the_start_opened` | The stop task is made to reach the device first (`start_delay` holds the start task before it takes the lock) and stops an idle device; the start then opens the stream and must stop it again. The mock's `with_stream_probe` flag proves the scanner is idle after `Capture::Idle`. | Yes: with the early-stop flag not set, the probe stays set; with `fetch_add`'s pre-increment value as the serial, the start task's "no newer start" test fails, so the stream also stays open. Both checked. |
| `a_panicking_worker_still_ends_its_registry_entry_and_tells_the_app` (worker tests) | Dropping `WorkerEnded` on a panic frees the pass's `ScanWorkers` entry and sends `ScanWorkerEnded` with `WorkerEndReason::Failed`. | The guard is the fix; without it the code after `worker.await` does not run at all. |
| `point_count_is_singular_only_for_one` (model tests) | "1 point" / "0 points" / "12,345 points". | Status wording only. |
| `a_continue_pressed_while_the_capture_is_stopping_is_refused_with_a_clear_reason` | Continue during Stop says "Wait for the capture to stop"; no pass is made; Continue after the stop adds a second session to the same pass (one pass, two sessions). | Yes: without the message the status assertion fails (the old code returned silently). |
| `a_save_then_continue_in_the_same_pass_appends_a_session_and_keeps_every_row` | After a save, Continue in the same pass appends a session (record has 2, `continued` set), keeps one pass, and the second save holds every row. | Consistency check. |
| `several_passes_with_different_settings_are_kept_apart` | Three passes with different tracking / colour / turntable settings: distinct ids and pass folders, each capture record stores its own `scan_config`, each has its own `raw.bin`; save + reopen keeps all three and their settings. | Consistency check. |
| `a_stream_that_ends_by_itself_ends_the_capture_with_an_error_and_keeps_the_pass` | The stream ends after 15 frames with no Stop: the app reaches Idle, says "Capture ended: the scanner stopped sending frames", tells the scanner to stop (the mock's stream probe is cleared), keeps the pass with an end time in its session, saves with every row, and a new capture can follow. | Yes: with the `ScanWorkerEnded` handling disabled, the capture never leaves `Running` and the test times out; with the app's stop call removed, the probe stays set (checked). |
| `a_tab_close_or_quit_while_scanning_does_not_touch_the_running_capture` | Closing the tab is refused (`tabs_held` = "Stop the capture first"), Save All on quit does nothing, the running worker keeps running, and only the normal Stop ends it. | Consistency check (the old code also refused; this pins it). |
| `a_pass_that_loses_tracking_and_is_continued_after_a_reconnect_tracks_again` | With the scanner knocked (frames 8-20) the pass logs lost frames and finds tracking again later in the same pass; Stop, reconnect with a normal motion, Continue: a second session tracks, one pass, points kept. | Consistency check. |

`settle_capture` no longer rewrites any file: the existing recording/replay/turntable tests now
rely on the worker's own final write, so they exercise the new path too.

## 3. Not verified / open

- **No real scanner and no window.** All of this is simulator + headless app tests. The POP 4
  driver's own stop/start behaviour (media server, `0xb04`, trigger-mode failure) is untouched.
- **A panicking scan worker** now frees its `ScanWorkers` entry and sends `ScanWorkerEnded`, so the
  app ends the capture and a save does not wait for it. The panic still poisons the pass's tracker
  mutex; the capture files are not written once more on that path (there is nothing more to log
  from a worker that panicked). Not seen on real data.
- `ScanStopped` itself is not tagged with a session. A stale one cannot outlive its stop because
  the state only becomes `Idle` through it, and a new start needs `Idle`; only `ScanWorkerEnded`
  needed the segment.
- The **early-stopped start** can leave an empty `pass-<n>/raw.bin` in the staging folder (the
  recorder was opened by `start_scan` before the stop). That was already possible before; the
  folder is skipped for a new pass id. Not cleaned up.
- After a device error the app now sends the scanner a Stop (the stream may have closed only on
  the host side). On a POP 4 whose media server no longer answers even that, the `sync`+`reboot`
  recovery in `docs/HANDOFF.md` §3 still applies.

## 4. How to rerun

```bash
cargo test --release -p scancraft -p scancraft-driver          # 210 (204 + 6 ignored) + 1 e2e + 11
cargo test --release --workspace                               # 747 passed, 0 failed, 22 ignored
cargo test --release -p scancraft -- a_stop_keeps_the_frame --nocapture
cargo test --release -p scancraft -- a_save_started_before --nocapture
cargo test --release -p scancraft -- a_stream_that_ends_by_itself --nocapture
cargo test --release -p scancraft -- a_stop_while_the_capture_is_still_starting --nocapture
```

Result on this run's commit `5bbc41b` (first run's tests plus the review fixes): 747 passed,
0 failed, 22 ignored for the whole workspace; app 210 (204 passed / 6 ignored), driver 11, e2e 1
(first run on `869c7ab`: 744 / 201 / 11 / 1). One earlier full app-suite run under load (first
run) failed the pre-existing
`a_continued_pass_of_a_read_only_project_keeps_both_sessions_when_saved_elsewhere`
(replay `missing > 0`); the runs after it passed it. Its path (raw recordings and replay) is not
touched here. The workspace build needs several GB of free space (a first attempt here hit
"No space left on device"; leftover `/tmp/scancraft-app-*` test folders had to go).

The old-code checks: temporarily disable the worker's final `write_capture_files_now` call, make
`ScanWorkers::wait` return `true` at once, or disable the `ScanWorkerEnded` branch, and run the
three tests above; each fails as described in §2.

## 5. Review fixes (run 2)

The reviewer's findings, each checked against the code first:

1. **medium — the "stop while starting" fix (§1.3) was dead code.** Confirmed, and there was a
   second defect on the same path: `stop_scan` never set `scan_stop_early`, and the start task
   compared `scan_serial.load()` with the value `fetch_add` returned *before* the increment, so
   the "no newer start" test was false even for the first start. Fixed both (`stop_scan` sets the
   flag when `Capture::Starting`; `serial` is the value after the increment). New test
   `a_stop_while_the_capture_is_still_starting_stops_the_stream_the_start_opened` holds the start
   task before it takes the device lock (test-only `ScanCraftApp::start_delay`) so the stop
   reaches the idle device first, then reads the scanner's state through the new
   `MockDevice::with_stream_probe`. It fails with either defect restored (checked separately).
2. **low — a panicking worker stayed in the registry.** Confirmed. The end task's cleanup is now
   `worker::WorkerEnded`, a `Drop` guard that frees the entry and sends `ScanWorkerEnded` on panic
   unwind; the final capture-file write still runs only on the normal path. Unit test
   `a_panicking_worker_still_ends_its_registry_entry_and_tells_the_app` (worker tests).
3. **low — a device error never asked the scanner to stop.** Confirmed; the `ScanWorkerEnded`
   handler now spawns the same `stop_scan` (without `ScanStopped`, so it cannot end a capture
   started since). `a_stream_that_ends_by_itself_ends_the_capture_with_an_error_and_keeps_the_pass`
   now asserts the mock's stream probe is cleared; it fails with the stop call removed (checked).
   The same handler's message was wrong for a worker that stopped for its own reason:
   `ScanWorkerEnded` now carries `WorkerEndReason` and the status then says
   "the scan worker stopped".
4. **low — "1 points".** Confirmed; `model::point_count` gives "1 point" / "12,345 points" and
   both capture status lines use it (`point_count_is_singular_only_for_one`).

Not a finding, but the reviewer's note about tests is right: the old quick-stop test never showed
whether the scanner was still streaming. The new test does, through the probe.

All four are fixed; nothing was refuted. Workspace and app test numbers after the fixes are in §4.
