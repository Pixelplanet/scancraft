# Capture-stop tracking CSV flake

## Finding

This was a test timing race. It did not expose a production row written early, late, or twice. The failing pre-change run read 0 CSV rows while the in-memory log had 3, after about 31 seconds. The test waited up to 30 seconds for an `ended_utc` marker but did not require that marker to arrive before comparing. The stop writer itself waits up to 30 seconds for raw recorder completion (`apps/scancraft/src/app.rs:5865–5869`; `crates/scancraft-driver/src/recording/mod.rs:658`), so the watchdog and writer timeout expired together and the test observed files before publication.

The test now pauses the worker at the row-publication boundary with a test-only condition-variable barrier (`apps/scancraft/src/capture.rs`, `apps/scancraft/src/worker.rs:1232–1235`). Because this synchronous barrier occupies a Tokio worker thread, the test supplies a four-worker runtime so its async device stop can still run on one-CPU runners. An RAII guard releases the barrier on both normal completion and panic, allowing Tokio runtime teardown to finish after a failed assertion. It joins the specific asynchronous stop writer before reading its snapshot. It compares stop CSV rows with the stop capture record and the live log, releases the queued frame, then waits for worker completion and checks the final files. A separate save-after-stop test checks the saved and reopened rows and processed count. Production still writes the same snapshots and does not change row accounting.

The 30-second stop-writer delay is explained by the simulator's bounded 16-frame stream channel (`crates/scancraft-driver/src/mock.rs:1574`). While the worker is paused, the mock producer continues generating frames until that channel fills; its next `send().await` blocks before the stream task can drop its raw recorder. The stop writer waits up to 30 seconds for recorder completion, then writes the snapshot. Thus the delay is expected for this test setup and reflects the writer's timeout behavior, rather than a measured 30-second lag on a real scanner.

## Event order

1. `ScanCraftApp::stop_scan` calls the device stop and sends `ScanStopped` only after that operation completes (`apps/scancraft/src/app.rs:2686–2698`).
2. The stop event ends the capture record and schedules the stop snapshot (`apps/scancraft/src/app.rs:5942–5960`). Its writer may wait up to 30 seconds for raw recorder completion (`apps/scancraft/src/app.rs:5865–5869`).
3. For each processed frame, `log_frame` appends one `TrackRow` and increments `frames.processed` while holding the same capture mutex (`apps/scancraft/src/worker.rs:1220–1279`).
4. The worker can still finish its queued frame after the stop snapshot. When it ends, it writes the capture files again; only after that does `WorkerEnded` remove the worker from the registry (`apps/scancraft/src/app.rs:2996–3016`; `apps/scancraft/src/worker.rs:113–116`). Saves wait for that registry.
5. The writer holds the capture mutex while writing the CSV and publishes `capture.json` afterward (`apps/scancraft/src/app.rs:5871–5875`; `apps/scancraft/src/capture.rs:451–465`). Thus the end marker denotes the completed stop snapshot. The old test compared rows without establishing this event; the new test joins the writer itself.

## Verification

- Before change: 200 runs under four concurrent test harnesses; 21 failures at the reported assertion (CSV 0 versus 3 live rows) and 3 initial-frame setup timeouts.
- After change: 200 runs under four concurrent `cargo test` processes; 0 failures and 0 setup timeouts.
- `cargo test --release -p scancraft --bin scancraft -- --skip discovery`: 667 passed, 2 failed, 28 ignored, 2 filtered out. Both failures were simulator frame timeouts in unrelated multi-pass/turntable tests; the target capture-stop test passed. The multi-pass test passed in isolation; the turntable test also timed out in isolation during a later pass after its first two passed. Logs: `/tmp/scancraft-release-tests.log`, `/tmp/scancraft-isolated-several.log`, `/tmp/scancraft-isolated-turntable.log`.
- Driver recording tests: 17 passed, 0 failed (`/tmp/scancraft-driver-recording-tests.log`). I/O capture tests: 6 passed, 0 failed (`/tmp/scancraft-io-capture-tests.log`).
- `git diff --check` passed. This Linux sandbox cannot confirm the reported Windows-only timing; a Windows run remains useful.

## Review

- The review's single-worker deadlock applies to the prior test: its barrier blocks one Tokio worker and `Runtime::new()` may create only one worker. This revision gives that test four workers explicitly.
- The review's panic teardown hang also applies: the old explicit release was reachable only on the success path. The barrier guard now releases during unwinding; a focused unit test simulates a panic while the worker is paused and joins it afterward.
- The original 200-run loop's CPU count and OS were not recorded, so those conditions cannot be reconstructed from this tree. The reviewer's separate one-CPU Linux reproduction is reported in the supplied review; this run's environment is Linux x86_64 with 6 visible CPUs.
- Verification rerun for this review: the barrier panic-unwind test passed, as did `a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files` (30.88 s). The release app suite with `--no-fail-fast -- --skip discovery` reported 666 passed, 4 failed, 28 ignored, and 2 filtered; the four failures timed out waiting for simulator frames in continued/reopened capture tests. The target capture-stop test passed. `scancraft-driver` recording tests passed (24), and `scancraft-io` capture tests passed (6). These simulator timeouts are consistent with the earlier full-suite run's frame-delivery failures; they remain unresolved here.
- The 200-run before/after stress loop was not repeated for this review-only follow-up. The new focused unwind test exercises the release-on-panic regression directly, and the capture-stop integration test was rerun on this Linux host.
