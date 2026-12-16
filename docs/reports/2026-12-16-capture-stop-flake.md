# Capture-stop tracking CSV flake

## Finding

This was a test timing race. It did not expose a production row written early, late, or twice. The failing pre-change run read 0 CSV rows while the in-memory log had 3, after about 31 seconds. The test waited up to 30 seconds for an `ended_utc` marker but did not require that marker to arrive before comparing. The stop writer itself waits up to 30 seconds for raw recorder completion (`apps/scancraft/src/app.rs:5865–5869`; `crates/scancraft-driver/src/recording/mod.rs:658`), so the watchdog and writer timeout expired together and the test observed files before publication.

The test now pauses the worker at the row-publication boundary with a test-only condition-variable barrier (`apps/scancraft/src/capture.rs`, `apps/scancraft/src/worker.rs:1232–1235`). It joins the specific asynchronous stop writer before reading its snapshot. It compares stop CSV rows with the stop capture record and the live log, releases the queued frame, then waits for worker completion and checks the final files. A separate save-after-stop test checks the saved and reopened rows and processed count. Production still writes the same snapshots and does not change row accounting.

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
