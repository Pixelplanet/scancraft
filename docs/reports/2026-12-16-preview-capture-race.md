# Preview stop racing capture start

## Finding

`ScanCraftApp::begin_capture` previously called `stop_preview()`, which spawned a device-lock
task, and then spawned a second task that called `start_scan()`. The two lock requests had no
ordering guarantee. The POP 4 driver's `stop_preview()` calls `stop_reported()` and
`shut_down_stream()`, which closes whichever stream is open, including a capture opened by the
other task. The mock had the same failure mode because preview and scan shared `streaming`.

This was reproduced deterministically with the new app regression test. A test-only delay held the
independent preview-stop task until after `start_scan`; under the old path the test failed with
`Capture ended: the scanner stopped sending frames`. The deterministic failure was observed on
2026-12-16 in the Linux sandbox.

## Changes

- `begin_capture` now clears preview UI state synchronously and stops the preview immediately
  before `start_scan`, in the same task while it holds the device lock.
- A preview-start task checks the capture serial after it acquires the device lock. If a capture
  was requested while that preview waited, it skips starting the preview.
- The mock has a separate preview flag. `stop_preview` ends its preview stream without stopping a
  scan stream. The scan producer selects between sending a frame and observing its stop flag, so
  it does not remain blocked on a full channel after Stop.

## Verification

- Regression test: failed with `Capture ended: the scanner stopped sending frames` when the old
  two-task path and shared mock stream flag were temporarily restored; passed with the fix.
- After-fix load loops (three test processes at once, 6 CPUs):
  - `a_continue_pressed_while_the_capture_is_stopping_is_refused_with_a_clear_reason`: 200/200 passed.
  - `continuing_a_pass_after_the_card_changed_runs_on_the_passs_own_settings`: 200/200 passed.
  - `a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files`: 200/200 passed.
- Before-fix load loops: `a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files`
  passed 200/200. The other two loops did not complete within about six minutes each; their active
  test invocations exceeded 60 seconds under simultaneous load, so the loops were stopped. The
  loop scripts only printed totals at completion, so exact partial counts are unavailable. This
  is consistent with the capture ending while the tests wait for it to start or stop.
- `cargo test --release -p scancraft --bin scancraft --no-fail-fast`: 680 passed, 0 failed,
  28 ignored (708 tests; 195.65 s).
- `cargo test --release -p scancraft-driver -p scancraft-driver-revopoint --no-fail-fast`:
  passed: `scancraft-driver` 63/63; `scancraft-driver-revopoint` 189 passed, 0 failed, 2 ignored;
  discovery ignored; examples-lock 2/2; framing/IMU 2/2; doc tests 1/1.

## Scanner safety

The change preserves the one-client-at-a-time device lock. It does not change the Revopoint
driver's behavior: `stop_preview` still shuts down whichever stream is open. Preview stop and
capture start are now ordered under one lock hold, avoiding a host-side media close during capture
startup.
