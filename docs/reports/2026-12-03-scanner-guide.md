# Adding a scanner: manual, conformance kit and template driver

Branch `agent/j-20261202-183103-16b0`, 2026-12-02/03. The kit and template measurements above
are from `41a7c9f`; the review fixes from the first run are later commits on the same branch,
with their own verification in the "Review fixes" section. No scanner hardware was available, so
everything here is verified against the simulator and a deliberately broken fake device, not
against a real third-party scanner.

## What was added

| Path | What |
| --- | --- |
| `docs/guides/adding-a-scanner.md` | The manual: Level 0 (vendor export into Import Scan), the driver contract with the real frame/type semantics, phases 0–6 with exit criteria and commands, hardware safety rules, legal/privacy, a starter prompt for a user's AI agent, troubleshooting, reference |
| `docs/guides/scanner-bringup-checklist.md` | The same phases as a fill-in checklist with exit criteria, evidence slots and a safety sign-off |
| `crates/scancraft-driver/src/conformance.rs` | The kit: 10 device checks plus `connect`, configurable timeouts, pass/fail/skip report, `skip_checks`/`gentle()` for the first hardware run, safety net that stops every stream between checks |
| `crates/scancraft-driver/examples/conformance.rs` | Runs the kit on a registered driver (`mock` by default; `--driver`, `--transport`, `--ports`, `--usb-interface`/`--usb-endpoint`, timeouts, `--skip-modes`, `--skip-recording`, `--skip-check`, `--gentle`, `--record-dir`) |
| `crates/scancraft-driver-template/` | Workspace crate: a commented fake device (plane + raised box, 160x120, 20 fps) that passes the kit, with a README saying which function to replace in which phase |
| `docs/README.md` | One row pointing at the manual and checklist |
| `crates/scancraft-driver/src/mock.rs` | Behaviour fix required by the kit: `start_scan` refuses modes the capabilities do not declare `Available`; `set_parameter` returns `InvalidParameter` for RGB/turntable/laser parameters it cannot honour (and for an unknown laser mode), instead of `Ok(())` |
| `crates/scancraft-driver/src/registry.rs` | `DriverRegistry::driver(id)` accessor for tools that run one driver, plus a test |

## The conformance kit

Checks, in report order:

`connect`, `device_info`, `capabilities`, `declared_modes`, `preview_start_stop`, `scan_stream`,
`pause_resume`, `stop_during_start`, `set_parameter_unsupported`, `recording`,
`disconnect_after_errors`.

- **Frames**: at least `frames` (default 5) within `frame_timeout`; size equals
  `DeviceInfo::depth_resolution`; `data.len() == w*h`; intrinsics present and finite with
  `fx, fy > 0`; timestamps and `frame_index` strictly increasing; at least one payload per frame;
  images sized `w*h*channels`; median non-zero depth inside `recommended_distance_range_mm` (catches
  raw counts, metres and a wrong `scale_mm`); a `FullFieldHd` stream must carry depth.
- **Lifecycle**: preview starts, yields frames, stops and the receiver closes; scan stops and
  closes; `pause_scan` twice then no frame for `pause_quiet` (after draining `pause_settle`), then
  `resume_scan` twice and a frame arrives; start immediately followed by `stop_scan` twice closes
  the stream; unsupported parameters derived from the capabilities (plus
  `extra_unsupported_params`) must return an error; recording writes bytes and
  `recording_info` describes the stream and lists existing non-empty files; `disconnect` twice
  while streaming closes the receiver.
- **Clean-up**: each check's failure path stops the stream it opened, and a safety net between
  checks calls `stop_preview` / `stop_scan`. Tested directly:
  `a_failed_scan_check_stops_the_stream_it_opened` uses `MockDevice::with_stream_probe` and asserts
  the probe is clear after a failed scan check.

### How the kit was validated (a broken fake per check)

`conformance::tests` wraps `MockDevice` in `FlawedDevice` with one defect per variant and asserts
the named check fails. A `FailingDriver` covers `connect`. Two further tests pin what must *not*
fail: a virtual device naming its transport freely, and an IMU channel while the device reports
the IMU off (the POP 4 does on firmware v5.3.99). All 18 tests pass; the last row is the clean-up
test.

| Flaw | Check that must fail | Test |
| --- | --- | --- |
| `connect` returns an error | `connect` (and nothing after it) | `a_failing_connect_is_reported` |
| empty `model` | `device_info` | `an_empty_model_is_caught` |
| no declared transports | `capabilities` | `a_missing_transport_is_caught` |
| advertises VCSEL `Available`, simulator refuses it | `declared_modes` | `a_mode_declared_available_that_does_not_start_is_caught` |
| `stop_preview` returns Ok but keeps sending | `preview_start_stop` | `a_preview_that_does_not_stop_is_caught` |
| depth `scale_mm` doubled (median 2x the range) | `scan_stream` | `a_wrong_depth_scale_is_caught` |
| depth intrinsics stripped | `scan_stream` | `missing_intrinsics_are_caught` |
| depth `data` one value short | `scan_stream` | `a_depth_buffer_of_the_wrong_length_is_caught` |
| every second timestamp set to 0 | `scan_stream` | `timestamps_going_backwards_are_caught` |
| `pause_scan` returns Ok but frames continue | `pause_resume` | `a_pause_that_keeps_sending_is_caught` |
| `stop_scan` returns Ok but leaves the stream open | `stop_during_start` | `a_stop_that_leaves_the_stream_open_is_caught` |
| `set_parameter` returns Ok for everything | `set_parameter_unsupported` | `accepting_an_unsupported_parameter_is_caught` |
| `set_recording` claims support but nothing is recorded / described | `recording` | `a_recording_that_writes_nothing_is_caught` |
| `disconnect` returns Ok but leaves a live stream open | `disconnect_after_errors` | `a_disconnect_that_leaves_the_stream_open_is_caught` |
| depth scale wrong + stream probe | scan check must leave no stream | `a_failed_scan_check_stops_the_stream_it_opened` |

The simulator itself passes all 11 checks with none skipped, and so does the template driver
(the template's test asserts no check is skipped):

```text
Conformance of Virtual Pro 3D: 11 passed, 0 failed, 0 skipped
  [PASS] connect  ...  [PASS] device_info ...  [PASS] capabilities ...
  [PASS] declared_modes ...  [PASS] preview_start_stop ...  [PASS] scan_stream ...
  [PASS] pause_resume ...  [PASS] stop_during_start ...
  [PASS] set_parameter_unsupported ...  [PASS] recording ...  [PASS] disconnect_after_errors
```

Measured on `41a7c9f`, Linux, release:

- `cargo test --release -p scancraft-driver -p scancraft-driver-template`: **35 passed, 0 failed,
  0 ignored** (30 driver incl. 18 conformance + 1 registry, 5 template) plus 1 doc test.
- `cargo run --release -p scancraft-driver --example conformance`: 11/11 pass, no skips.
- `cargo check --all-targets` for both crates: no warnings.
- `cargo test --release --workspace -j2`: **921 passed, 0 failed, 22 ignored**. The first
  workspace attempt at `-j4` was OOM-killed (signal 9) while thin-LTO-linking
  `scancraft-splat`'s ignored GPU test on the 7 GB machine; that test binary builds and links at
  `-j1`/`-j2`, which is how the final run was made.

## Ways the checks could still be wrong

- **The kit cannot judge geometry.** A driver sending a perfectly shaped but wrongly calibrated
  cloud passes `scan_stream`. Phase 2's flat-target RMS and known-size checks remain mandatory; the
  manual says so.
- **`pause_quiet` on real hardware.** Frames buffered in the transport may arrive after
  `pause_scan`; the kit drains for `pause_settle` first. A driver with several hundred ms of
  buffering should raise `pause_settle`/`pause_quiet` in its options rather than fail.
- **`declared_modes` starts real emitters.** On hardware, run with `--skip-modes` (or `--gentle`)
  until the laser behaviour is known; the kit always stops each mode it starts.
- **The kit is not passive.** `stop_during_start` (stop before the first frame) and
  `disconnect_after_errors` (disconnect during a live stream) are the host-side actions that
  wedged the POP 4's media server. `--gentle` leaves them out (with pause, recording and mode
  switching) for the first run; guide §5 lists the full set.
- **The template's recording format has no decoder** in `apps/scancraft/src/replay.rs` yet (the
  manual and template README name the switch). Until then template passes cannot be replayed in
  the app; the conformance `recording` check only verifies that bytes were written and described.
- **No real third-party driver was written**, so the manual's phase estimates are from the POP 4
  history, not measured on a new device.

## Review fixes

The review of the first run found 7 problems (0 high, 2 medium, 5 low). Each was checked against
the code first; all 7 held and are fixed in their own commits.

| # | Severity | Verdict | What changed |
| --- | --- | --- | --- |
| 1 | medium | fixed | `examples/conformance.rs` gained `--ports control,data,imu`, `--usb-interface` and `--usb-endpoint`; the POP 4 values are defaults and the guide says so, so another vendor's driver no longer gets the POP 4's ports/interface/endpoint silently. |
| 2 | medium | fixed | The kit's own stop paths were undocumented. Added `ConformanceOptions::skip_checks` (reported as SKIP), `ConformanceOptions::gentle()` (one start and stop after frames), example flags `--skip-check` and `--gentle`, guide §5 "know what the conformance kit does" and a checklist safety sign-off item. |
| 3 | low | fixed | Template README and the starter prompt now say the example runner checks the simulator; the template's own test / the new crate's conformance test is what checks a driver. |
| 4 | low | fixed | Template `pause_scan` and `paused` comments: the receiver stays open, and the frame counter does not advance while paused. |
| 5 | low | fixed | Guide: "phase 3b" → §3.8 / phase 3 item 8; "turn `--` modes on" → "drop `--skip-modes`". |
| 6 | low | fixed | The six broken-fake tests now also assert the failure detail (`its data has`, `older than the previous`, `must stop sending`, `kept sending frames`, `recording`, `after disconnect the stream`). |
| 7 | low | fixed | `MockDriver` can carry a mode table and hands it to `MockDevice`; `ScanCraftApp::new` takes the optional table (it must be in place before `StartConnection::Mock` connects), so `--mock-modes pop4` changes what the simulator reports *and* starts. Tests at device and app level. |

Verification after the fixes: `cargo test --release -p scancraft-driver` **33 passed, 0 failed**
(+1 doc test), including the new skip/gentle and mock mode-table tests;
`cargo test --release --workspace -j2` **925 passed, 0 failed, 22 ignored** (up from 921; the four
new tests are two kit tests, the device mode-table test and the app test). Example smoke runs:
`--gentle` 6 passed / 0 failed / 5 skipped (exit 0); an unknown `--skip-check` and a malformed
`--ports` print the usage and exit 2; `wifi:` accepts `--ports` and `--usb-endpoint`.

## How to rerun

```bash
cargo test --release -p scancraft-driver -p scancraft-driver-template
cargo run --release -p scancraft-driver --example conformance                 # simulator
cargo run --release -p scancraft-driver --example conformance -- --gentle     # first hardware run
cargo run --release -p scancraft-driver --example conformance -- --frames 20  # longer stream
cargo test --release --workspace                                             # once
```
