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
- `stop_preview` publishes a generation before scheduling its device call. Capture startup adopts
  any uncompleted generation under its lock; the delayed stop task checks the scan serial and
  completion generation and skips after a capture took ownership.
- The mock has a separate preview flag. `stop_preview` ends its preview stream without stopping a
  scan stream. The scan producer selects between sending a frame and a `watch` stop signal, so it
  does not remain blocked on a full channel after Stop.
- The app regression tests use `StopEverythingOnPreviewStop`, a wrapper around the separate-flag
  mock whose `stop_preview` also ends the scan stream like the POP 4 driver. With the app ordering
  and pending-generation protections temporarily reverted, both regression tests failed with
  `Capture ended: the scanner stopped sending frames`; with the protections restored, both passed.

## Verification

- Machine: Linux x86_64 sandbox VM `ap-j-20261216-195252-ef53`, 6 CPUs.
- Previous run before-fix stress: `a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files`
  passed 200/200. The two Continue loops did not finish in about six minutes each; active test
  invocations exceeded 60 seconds under simultaneous load and the scripts printed counts only at
  completion, so exact partial counts are unavailable. Those runs used the original plain
  `MockDevice`, whose shared `streaming` flag made `stop_preview` stop a capture. The deterministic
  regression now uses the real-driver-like wrapper described above.
- This run's non-test `cargo check -p scancraft --bin scancraft`: passed.
- Focused wrapper regressions with protections reverted: both failed with `Capture ended: the
  scanner stopped sending frames`. With protections restored: both passed.
- After-fix concurrent stress loops (three test processes):
  - `a_continue_pressed_while_the_capture_is_stopping_is_refused_with_a_clear_reason`: 200/200.
  - `continuing_a_pass_after_the_card_changed_runs_on_the_passs_own_settings`: 200/200.
  - `a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files`: 200/200.
- `cargo test --release -p scancraft --bin scancraft --no-fail-fast`: 681 passed, 0 failed,
  28 ignored (709 tests; 221.07 s).
- `cargo test --release -p scancraft-driver -p scancraft-driver-revopoint --no-fail-fast`:
  passed: `scancraft-driver` 63/63; `scancraft-driver-revopoint` 189 passed, 0 failed, 2 ignored;
  discovery ignored; examples-lock 2/2; framing/IMU 2/2; doc tests 1/1.

## Scanner safety

The change preserves the one-client-at-a-time device lock. It does not change the Revopoint
driver's behavior: `stop_preview` still shuts down whichever stream is open. Preview stop and
capture start are now ordered under one lock hold, avoiding a host-side media close during capture
startup.
