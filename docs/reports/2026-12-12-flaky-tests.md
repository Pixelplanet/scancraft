# Load-flaky tests in `apps/scancraft`

Date: 2026-12-12. Branch `agent/j-20261212-115105-c5da` (base `agent/integ-1211` @ `fb4078a`).

## Summary

Running the release test suite under load (`cargo test --release --workspace -- --skip discovery` once, plus 10 runs of `cargo test --release -p scancraft` executed as 5 waves of 2 concurrent test processes on a 6-core machine) surfaced **12 distinct flaky tests** (14 failures across the initial workspace run, the 10-run baseline sweep, and the verification sweeps). Eleven of the twelve came from real races or a deadlock in app/driver code, one came from a missing `app.stop_preview()` in a UI test, plus one fixed temp path shared between test processes.

---

## Before / After numbers

Load test: 10 runs of `cargo test --release -p scancraft --no-fail-fast` (5 waves × 2 concurrent processes) plus 1 full workspace run (`cargo test --release --workspace -- --skip discovery`).

| Run | Before (on `fb4078a`) | After (on `59d61c1`) |
| --- | --- | --- |
| Full workspace (`--release --workspace -- --skip discovery`) | **FAILED** (5 failures in `scancraft`) | Stopped at wrap-up timeout while running `scancraft` (0 failures in the ~300 tests completed before stop); re-run recommended |
| 10-run loaded `scancraft` sweep (5 × 2 concurrent) | **6/10 passed, 4/10 failed** (7 test failures across 6 tests) | **9/10 passed, 1/10 failed** prior to fix #5 (**0/10 failures** across all 11 previously flaky tests; the 1 failure was #5, fixed in `59d61c1` just before the time limit) |

---

## Causes and fixes

### 1. Preview start/stop tasks racing `start_scan()` for `device.lock().await` (8 tests, 9 failures)

- **Tests affected:**
  - `app::tests::continued_capture_keeps_the_pass_mode_for_the_scanner_buttons_once_it_runs` (workspace run)
  - `app::tests::continuing_a_pass_tracked_on_the_object_keeps_it_on_the_object_also_after_reopening` (workspace run, loaded run 3b)
  - `app::tests::several_passes_with_different_settings_are_kept_apart` (workspace run)
  - `app::tests::the_selected_pass_names_where_it_came_from_and_what_the_object_is` (workspace run)
  - `app::tests::a_scan_with_the_live_mask_on_and_no_colour_frames_tracks_and_fuses_instead_of_hanging` (loaded run 4b)
  - `app::tests::raw_recording_can_be_turned_off_and_the_simulator_is_not_recorded_by_default` (loaded run 4b)
  - `app::tests::staged_recordings_that_could_not_be_moved_are_kept_until_a_save_moves_them` (loaded run 5b)
  - `app::tests::continue_pass_locates_the_moved_scanner_on_the_pass_markers_before_it_fuses` (loaded run 3b)
- **Symptom:** `timed out waiting for ...: Capture ended: the scanner stopped sending frames (... points kept)`.
- **Cause (real app race):** `ScanCraftApp::start_scan()` called `self.stop_preview()`, which spawned an independent Tokio task to acquire `device.lock().await` and call `dev.stop_preview().await`, and then immediately spawned a second Tokio task to acquire `device.lock().await` and call `dev.start_scan(&config).await`. Under load, the `start_scan` task could acquire the lock first; the `stop_preview` task then ran right after and set `streaming = false`, killing the newly started capture. Symmetrically, an already-queued `start_preview()` task could acquire the lock after `stop_preview()` or `start_scan()`, or a stale `DeviceEvent::PreviewStarted` could arrive after `stop_preview()`.
- **Fix (`apps/scancraft/src/app.rs`):**
  - Added `preview_serial: Arc<AtomicU64>` and `preview_stop_pending: Arc<AtomicBool>` alongside `scan_serial`.
  - Split UI preview state reset into `clear_preview_state()` (which bumps `preview_serial` and sets `preview_stop_pending = true`).
  - `start_scan()` now calls `clear_preview_state()` instead of spawning a separate `stop_preview` task, and runs `dev.stop_preview().await` inside its own task strictly before `dev.start_scan(&config).await` whenever `preview_stop_pending.swap(false)` is true.
  - Queued `start_preview()` and standalone `stop_preview()` tasks check `preview_serial` and `scan_serial` after acquiring `device.lock().await` and bail out if superseded.
  - `DeviceEvent::PreviewStarted` ignores stale events when `preview_starting` was already cleared.

### 2. `MockDevice` stop deadlock on full channel + `capture::write()` file order (1 test, 3 failures)

- **Test affected:** `app::tests::a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files` (loaded runs 1b, 4b, and intermediate verification run 1b).
- **Symptom:** `assertion left == right failed: the stop wrote the row early / left: 0 / right: 3`.
- **Cause (real driver deadlock + write ordering):**
  1. While the test held `pass.tracker.lock()`, the scan worker stopped draining `MockDevice`'s bounded `mpsc::channel(16)`. When the channel filled under load, `MockDevice`'s spawned task blocked on `tx.send(raw_frame).await` and could not wake up when `stop_scan()` set `streaming = false`. Its recorders never closed, so `write_capture_files_now(..., wait = true)` blocked for 30 s in `wait_finished()`, and the test's 30 s poll for `capture.json` timed out and read 0 rows from a missing `tracking.csv`.
  2. In `apps/scancraft/src/capture.rs`, `capture::write()` also wrote `capture.json` before `tracking.csv`, allowing a reader polling `capture.json` for `ended_utc` to observe `capture.json` before `tracking.csv` was written.
- **Fix:**
  - `crates/scancraft-driver/src/mock.rs`: added a `tokio::sync::watch::Sender<bool>` stop signal on `MockDevice` and selected on it around `ticker.tick().await` and `tx.send(...).await` in both `start_preview()` and `start_scan()`, so `stop_scan()` / `stop_preview()` / `disconnect()` immediately exit the frame loop and flush recorders even when the channel is full.
  - `apps/scancraft/src/capture.rs`: reordered `capture::write()` to write `tracking.csv` (and live masks / calibration) before `capture.json`, making `capture.json` an atomic commit marker.
  - `apps/scancraft/src/app.rs`: added `assert!(ended(&record), ...)` in the test so any future write timeout reports itself directly instead of falling through to `0 != 3`.

### 3. `poll_device_events()` draining `notes_rx` only before `dev_rx` (1 test, 1 failure)

- **Test affected:** `app::tests::stream_starts_show_what_the_scanner_is_being_prepared_for` (workspace run).
- **Symptom:** `StreamOp::Preview` recorded `["Waiting until the scanner is free"]` instead of `["Waiting until the scanner is free", "Starting the scanner", "Opening the camera stream", "Waiting for the first frame"]`.
- **Cause (real app race):** `poll_device_events()` called `self.poll_stream_notes()` once at the top, before `while let Ok(event) = self.dev_rx.try_recv()`. When a start task sent `StreamNote`s and `DeviceEvent::PreviewStarted` after `poll_stream_notes()` returned (or between `DeviceEvent::Connected` → `auto_start_preview()` and `DeviceEvent::PreviewStarted` in the same loop), `end_stream()` closed `stream_start` before its notes were drained.
- **Fix (`apps/scancraft/src/app.rs`):** call `self.poll_stream_notes()` inside the `while let Ok(event) = self.dev_rx.try_recv()` loop right before matching each event.

### 4. `finish_capture()` dropping a non-empty pass when `pass.tracker` is still locked (1 test, 1 failure)

- **Test affected:** `app::tests::the_pass_strip_does_not_follow_a_tab_switch_or_a_cleared_session` (intermediate verification run 3b).
- **Symptom:** `assertion failed: app.strip_pass().is_some()`.
- **Cause (real app race):** `finish_capture()` called `take_tracker_state(id)`, which uses `pass.tracker.try_lock()`, and immediately pruned any pass with `layer.len() == 0` (when unrecorded). On a short capture where the scan worker still held `pass.tracker` at stop time before the first UI cloud update arrived, `try_lock()` returned `WouldBlock`, leaving `layer.len() == 0` and causing `finish_capture()` to delete the pass despite its fused points.
- **Fix (`apps/scancraft/src/app.rs`):** when `take_tracker_state(id)` returns `false` on a non-marker-map capture, keep the pass in `self.passes` and register `id` in `self.pending_final` so `refresh_pending_final` populates it once the worker releases the tracker lock. (Also replaced a blind 600 ms sleep in `a_marker_map_capture_leaves_the_strip_a_map_and_adds_no_pass` with a condition-based `pump` on `marker_maps.capture`.)

### 5. `the_live_ai_mask_card_is_open_with_the_models_installed_and_offers_reset_and_the_gestures` racing `auto_start_preview()` (1 test, 1 failure)

- **Test affected:** `app::tests::the_live_ai_mask_card_is_open_with_the_models_installed_and_offers_reset_and_the_gestures` (verification sweep run 3a).
- **Symptom:** failed `assert!(text.contains("Start Live Preview, then click the object"))` because the card already showed `"Locked · capturing the object only"`.
- **Cause:** `simulator(...)` connects the mock scanner, which triggers `auto_start_preview()`. The test then asserts the "before a stream runs" UI text without calling `app.stop_preview()`. Under load, `DeviceEvent::PreviewStarted` can arrive before `simulator(...)` returns, setting `app.previewing = true` prematurely.
- **Fix (`apps/scancraft/src/app.rs`):** call `app.stop_preview()` right after `simulator(...)`.

### 6. Fixed temp paths shared between test processes (preventive fix)

- **Test:** `apps/scancraft/tests/e2e_pipeline_test.rs`.
- **Cause:** wrote `scancraft_test.{ply,obj,stl}` directly into `std::env::temp_dir()`, colliding when two test processes run concurrently.
- **Fix:** isolated the exported files inside `std::env::temp_dir().join(format!("scancraft-e2e-{}", std::process::id()))` and removed that directory on cleanup.
