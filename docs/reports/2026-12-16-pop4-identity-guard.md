# POP 4 USB identity guard (`2207:110C` shared with MetroX) — 2026-12-16

Branch: `agent/j-20261216-113741-81d3` (base: `dev`).

## 1. Problem

The Revopoint MetroX shares USB VID/PID `2207:110C`, the `"REVO_PRODUCT"` product string, depth on
`MI_00`, the UVC extension-unit GUID (`C2211A6D-787E-3C4A-AC06-7E434B676F9A`) and a HID interface
on `MI_04` with the Revopoint POP 4. Previously, `scancraft-driver-revopoint` listed every
`vid_2207&pid_110c&mi_00` camera on Windows as a POP 4 / Revopoint scanner and `open()` / `connect`
opened its XU and `MI_04` HID interface without verifying the camera model, which would send POP 4
root-shell HID reports (`/tmp` helper running `/vendor/usr/bin/zx_cmd.cgi`, `get_sn`, `download`,
`get_IMUStatus`, `rk_preisp`) to a MetroX or any other `2207:110C` camera.

## 2. Changes (`file:line`)

- **`crates/scancraft-driver-revopoint/src/usb/identify.rs`** (new, platform-independent):
  - `REVOPOINT_VID` / `REVOPOINT_PID` (`:27-28`), `POP4_REQUIRED_Y16_SIZES` (`:36-41`: `640x512`,
    `640x1024`, `640x2560`, `1920x512`), `POP4_KNOWN_Y16_SIZES` (`:45-51`: adds `2560x1024` from
    firmware `v5.3.99`), `POP4_KNOWN_FIRMWARE_MAJOR` (`:54`: `5`), and `NON_POP4_FIRMWARE_MAJORS`
    (`:61`: `&[2]`, MetroX `v2.x`).
  - `UsbIdentity` (`Pop4` / `NotPop4` / `Unknown`, `:65-80`), `normalize_sizes` (`:85-90`),
    `parse_firmware_major` (`:98-109`), `is_known_non_pop4_firmware` (`:113-115`),
    `unseen_firmware_major_log` (`:120-124`), and `classify` (`:139-169`): **Y16 frame sizes
    decide.** POP 4 Y16 sizes classify as `Pop4` unless read-only XU selector 6 reports a major in
    `NON_POP4_FIRMWARE_MAJORS` (currently `v2.x` MetroX -> `NotPop4`); future/unseen majors (e.g.
    `v6.x`), empty, or unreadable firmware continue as `Pop4`. Missing, incomplete, foreign, or
    mixed Y16 sizes are never `Pop4`, regardless of firmware.
  - `format_y16_sizes` (`:173-179`), `skipped_camera_log` (`:182-184`, `"2207:110C camera is not a
    POP 4 (Y16 sizes ...), left for other drivers"`), and `refusal_message` (`:188-201`, `"This
    2207:110C camera is not a Revopoint POP 4 (it offers ...); ScanCraft's POP 4 driver will not
    send it commands"`). Neither ever includes a serial number.
  - Platform-independent seam: `DepthCandidate`, `ListedPop4`, `OpenedPop4`, `UsbBackend`
    (`:205-276`), `list_pop4` (`:281-300`) and `open_pop4` (`:307-400`). `list_pop4` only reads
    Y16 media types and skips/logs non-POP 4 cameras; `open_pop4` checks Y16 sizes first (Gate 1,
    before XU or HID) and then read-only XU selector 6 firmware (Gate 2, before HID; logs one
    `info` line `"POP 4 frame sizes with firmware major vN, not seen before; continuing"` when a
    parsed major is not `v5`), and an explicit `serial` never bypasses either gate.
- **`crates/scancraft-driver-revopoint/src/usb/mod.rs:24,31`**: exports `pub mod identify` and
  `pub use identify::{classify, UsbIdentity}`.
- **`crates/scancraft-driver-revopoint/src/usb/windows.rs`**:
  - `is_y16_subtype` (`:173-175`) and `y16_sizes_from_source` (`:179-208`): read-only Media
    Foundation `CreatePresentationDescriptor` / `GetMediaTypeHandler` query for `Y16 `
    `MF_MT_FRAME_SIZE` (starts no stream, touches no XU or HID).
  - `WindowsUsbBackend` (`:211-281`) implements `identify::UsbBackend`: `probe_y16_sizes` activates
    the `IMFMediaSource`, reads its Y16 sizes, and immediately drops/shuts it down; `open_hid`
    runs only after both gates confirm `Pop4` and stores any failure in `UsbLink::hid_error`.
  - `list()` (`:287-290`) delegates to `identify::list_pop4`; `UsbScanner` is aliased to
    `identify::ListedPop4` (`:62`).
  - `open()` (`:330-358`) delegates to `identify::open_pop4` and binds `rgb_link` to the verified
    POP 4's `composite_id` / `serial` (falling back to the sole RGB link only when `sole_device` is
    true).
  - `HidCommands::open` (`:548-558`) is now private (`fn open(composite, sole_device)`) so no
    external caller can open a `vid_2207&pid_110c&mi_04` HID device without going through `open()`.
    The unmatched single-HID fallback is allowed only when `sole_device == true` (no other
    `2207:110C` depth camera attached).
- **`crates/scancraft-driver-revopoint/src/driver.rs:72-123`**: `discovered_from_usb` maps verified
  `ListedPop4` entries to `DiscoveredDevice` with `model_name: "Revopoint POP 4"`; `usb_devices()`
  uses it on Windows and returns `Vec::new()` on non-Windows.
- **`crates/scancraft-driver-revopoint/examples/usb_hid_check.rs:44-48`**: reports `link.hid_error`
  instead of retrying `HidCommands::open(None)`.
- **`crates/scancraft-driver-revopoint/examples/usb_probe.rs:46-48,143-172,224-239,245,274,310-322,506-529`**:
  checks `identify::classify` on Y16 sizes and read-only XU selector 6 (`require_pop4`) before any
  XU write (`info` file reads via selector 1, `cmd` selector 7, `stream --send` selector 7) and
  before `selectors` vendor reads. `info --no-files` remains read-only for diagnostics.
- **`crates/scancraft-driver-revopoint/src/usb/fake.rs:25-33,56-59,100`**: tracks total
  `XuChannel::set` calls (`xu_writes()`) across every selector (1, 7, etc.) for tests.
- **Docs**:
  - `docs/architecture/usb-transport.md` (§1 subsection + §5 safety rule)
  - `docs/protocol/device-internals.md` (§1 USB identity guard note)
  - `docs/open-issues.md` (§4.3 open item noting the local Windows POP 4 check is pending)

## 3. Audit of every other path to a `2207:110C` device

- **Windows `RevopointDriver::discover()` / `connect()`**: go through `usb::windows::list()` ->
  `identify::list_pop4()` and `RevopointDevice::new_usb()` -> `usb::windows::open()` ->
  `identify::open_pop4()`. A user- or project-supplied `DeviceTransport::Usb { vid: 0x2207, pid:
  0x110C, serial: Some(...) }` always passes through `open_pop4`, which re-verifies Y16 sizes and
  XU 6 firmware before opening HID or returning a `UsbLink` (and therefore before `UsbControl` /
  `get_sn` / `download` / `get_IMUStatus` / `rk_preisp`).
- **Linux / non-Windows**: `usb_devices()` returns `Vec::new()`; `RevopointDriver::connect()`
  rejects every `DeviceTransport::Usb` with `"Revopoint over USB needs Windows (POP 4, 2207:110C);
  connect over Wi-Fi"`. `RevopointDevice::new_usb` and `src/usb/windows.rs` are `#[cfg(windows)]`
  only; there is no Linux USB transport in the driver.
- **Other `src/usb/` modules**: `hid.rs` and `frames.rs` do no I/O; `shell.rs` and `control.rs`
  only act on an injected `XuChannel` / `CommandSink`. On Windows, both `KsXu::find` and
  `HidCommands::open` are private to `windows.rs`, so the only way to obtain either handle is
  `usb::windows::open()`.
- **USB examples**:
  - `mode_check.rs`: connects through `RevopointDriver::connect`.
  - `usb_dsplog.rs`, `usb_hid_check.rs`, `usb_netinfo.rs`, `usb_wifi_mode.rs`, `wifi_settings.rs`:
    all open through `usb::windows::open(None)`.
  - `usb_probe.rs`: had its own MF/KS code; now guarded with `identify::classify` before any XU
    write (`info` file channel, `cmd`, `stream --send`) and before `selectors`.
- **App (`apps/scancraft/src/`)**:
  - No USB auto-connect on startup (`StartConnection` supports only `None`, `Mock`, `Replay`,
    `Ip`).
  - No USB auto-reconnect on disconnect (`DeviceEvent::Disconnected => {}`).
  - Saved projects store `active_transport` in `capture.json` only as redacted metadata
    (`hmac:...` serial) and never pass it to `connect`.
  - Every UI or `--auto` connect goes through `DriverRegistry::connect` -> `RevopointDriver::connect`.

## 4. Tests (what each proves; all fail on `dev`)

All new tests are platform-independent and run on Linux; on `dev`, `usb::identify`, `list_pop4`,
`open_pop4`, `discovered_from_usb` and the `windows.rs` / `usb_probe.rs` wiring do not exist, so
every new test fails on `dev`:

- `usb::identify::tests::classifies_pop4_y16_lists_with_and_without_firmware`: verifies full 5-size
  (`v5.3.99`) and 4-size (All3DScan) POP 4 lists, unsorted with frame-rate duplicates, with `None`
  and with `v5.x` firmware strings -> `Pop4`.
- `usb::identify::tests::rejects_metrox_y16_lists_regardless_of_firmware`: verifies MetroX Y16
  lists (`800x600`, `1600x1200`, variants) -> `NotPop4`, even when paired with conflicting `v5.x`
  firmware.
- `usb::identify::tests::treats_empty_and_incomplete_lists_as_unknown_not_pop4`: verifies empty,
  zero-dimension, and partial POP 4 subsets -> `Unknown` (`!is_pop4()`), even with `v5.x` firmware
  (firmware alone cannot confirm POP 4), and `NotPop4` with `v2.x` firmware.
- `usb::identify::tests::rejects_mixed_and_unknown_y16_sizes`: verifies mixed POP 4 + MetroX, mixed
  POP 4 + unknown, and purely unknown Y16 size lists -> `NotPop4`.
- `usb::identify::tests::firmware_gate_refuses_known_non_pop4_majors_and_allows_future_or_unreadable_firmware`:
  verifies POP 4 Y16 sizes + known non-POP 4 major (`v2.2.02...`, `v2.0.0`, `V2.9.1`) -> `NotPop4`;
  POP 4 Y16 sizes + future/unseen majors (`v6.1.0...`, `v6.0`, `v3.1.2`, `v20.1.0`, `v50.1.0`),
  empty, or unreadable firmware -> `Pop4`; and checks `unseen_firmware_major_log` wording.
- `usb::identify::tests::log_and_refusal_messages_match_contract_and_omit_serials`: verifies the
  exact `list()` info log wording and `open()` refusal error wording.
- `usb::identify::tests::list_omits_metrox_and_uses_only_readonly_mf_enumeration`: via
  `FakeBackend`, proves `list_pop4` omits MetroX, returns only POP 4, and makes zero XU or HID
  calls.
- `usb::identify::tests::list_returns_empty_when_only_metrox_empty_or_unreadable_cameras_are_present`:
  proves MetroX, empty-Y16, and unreadable cameras are all omitted with zero XU/HID calls.
- `usb::identify::tests::open_refuses_metrox_before_xu_or_hid_with_clear_error`: proves `open_pop4`
  refuses a MetroX with the exact error message and records zero XU opens, zero `XuChannel::set`
  writes, zero HID opens and zero HID reports.
- `usb::identify::tests::open_cannot_be_bypassed_by_a_pop4_serial_handed_in_by_caller_or_project`:
  proves an explicit POP 4-shaped serial (`D00000000B0S00E1B`) matching a MetroX-like camera still
  fails before XU/HID and never leaks the serial in the error.
- `usb::identify::tests::open_refuses_known_non_pop4_firmware_before_opening_hid`:
  proves a camera with POP 4 Y16 sizes but MetroX `v2.x` firmware fails at Gate 2 with exact call
  sequence `[Activate, OpenXuReadFw]` and zero HID opens or XU/HID writes.
- `usb::identify::tests::open_accepts_pop4_with_future_empty_or_unreadable_firmware`:
  proves a POP 4 with `v6.1.0...`, `""`, or unparseable selector-6 firmware succeeds in strict
  `[Activate, OpenXuReadFw, OpenHid]` order (these failed before the review follow-up).
- `usb::identify::tests::open_checks_y16_and_firmware_strictly_before_opening_hid_on_a_pop4`:
  proves a real POP 4 executes `[Activate, OpenXuReadFw, OpenHid]` in strict order with zero
  commands sent during open.
- `usb::identify::tests::open_refuses_empty_y16_camera_and_xu_error_without_opening_hid`: proves
  empty Y16 sizes fail at Gate 1 (zero XU/HID) and XU lookup errors fail at Gate 2 (zero HID).
- `usb::identify::tests::open_skips_metrox_and_opens_coattached_pop4_without_touching_metrox_xu_or_hid`:
  proves when both MetroX (sorting first) and POP 4 are plugged in, `open_pop4(None)` skips MetroX
  without touching its XU/HID and opens only POP 4 with `sole_device = false`.
- `usb::identify::tests::windows_usb_binding_and_usb_probe_are_wired_through_the_identity_guard`:
  structural check confirming `windows::list` delegates to `list_pop4`, `windows::open` delegates
  to `open_pop4`, `HidCommands::open` is not `pub`, and `examples/usb_probe.rs` calls
  `identify::classify`.
- `driver::tests::discovered_from_usb_builds_pop4_entries`: proves verified `ListedPop4` entries
  map cleanly to `"Revopoint POP 4"` `DiscoveredDevice`s (with or without serial).

## 5. Verification

### Linux tests

`cargo test --release --no-fail-fast -p scancraft-driver-revopoint -p scancraft-driver`:
```text
     Running unittests src/lib.rs (target/release/deps/scancraft_driver-fe52127ea18596d3)
test result: ok. 39 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 7.20s
     Running unittests src/lib.rs (target/release/deps/scancraft_driver_revopoint-61756e20bde2b08e)
test result: ok. 129 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 11.66s
     Running tests/test_discovery.rs (target/release/deps/test_discovery-69e72de3cf3cdeba)
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.50s
     Running tests/test_examples_lock.rs (target/release/deps/test_examples_lock-e9f37efd8c07a777)
test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
     Running tests/test_framing_and_imu.rs (target/release/deps/test_framing_and_imu-a0c03fa3bd360089)
test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
   Doc-tests scancraft_driver
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.03s
   Doc-tests scancraft_driver_revopoint
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
```

`cargo test --release -p scancraft --bin scancraft -- --skip discovery` (run 1, unchanged app code):
```text
     Running unittests src/main.rs (target/release/deps/scancraft-0e9a438b7a111438)
test result: ok. 489 passed; 0 failed; 20 ignored; 0 measured; 1 filtered out; finished in 149.29s
```

### Windows cross-compilation (`x86_64-pc-windows-msvc`)

- `SCANCRAFT_ACCEPT_MSVC_LICENSE=1 SKIP_INSTALLER=1 packaging/cross/build_windows.sh` (run 1):
  passed (SDK `10.0.26100`, CRT `14.44.17.14`; built `scancraft.exe`, `mode_check.exe`,
  `live_scan.exe`, `stream_probe.exe`, `merge_ply.exe`, `solid_ply.exe`, PE checks clean, packaged
  `scancraft-0.3.0-windows-x64.zip`).
- `cargo-xwin check --target x86_64-pc-windows-msvc -p scancraft-driver-revopoint --all-targets`
  (run 2, after review update):
  ```text
      Checking scancraft-driver-revopoint v0.3.0 (/home/agent/workspace/repo/crates/scancraft-driver-revopoint)
      Finished `dev` profile [optimized + debuginfo] target(s) in 2.46s
  ```
  Zero warnings in `scancraft-driver-revopoint` (verifies `windows.rs`, `usb_probe.rs`,
  `usb_hid_check.rs`, `usb_dsplog.rs`, `usb_netinfo.rs`, `usb_wifi_mode.rs`, `wifi_settings.rs`,
  and all Windows unit tests compile cleanly).

## 6. What could not be run on Linux

- Real-hardware Windows Media Foundation enumeration and connect against a physical Revopoint POP 4
  (and against a physical Revopoint MetroX if available) cannot run in this Linux sandbox. The
  owner runs the local Windows POP 4 check (`mode_check discover`, `mode_check usb ...`, and the
  app's Find Scanners / Connect); tracked in `docs/open-issues.md` §4.3.

## 7. Review

The Nemotron review of run 1 (`025867e`..`4901c7f`) reported no high or medium findings and two
low findings:

1. **Firmware major / unreadable selector 6 lock-out risk (low — resolved per owner decision):**
   run 1 rejected POP 4 Y16 frame sizes when XU selector 6 returned a future major (e.g. `v6.x`)
   or an empty/unreadable string; because Revo Scan updates POP 4 firmware automatically, that
   could lock the owner out of USB after a firmware update. Changed so **Y16 frame sizes decide**:
   matching POP 4 sizes classify as `Pop4` unless selector 6 positively matches a known non-POP 4
   major in `NON_POP4_FIRMWARE_MAJORS` (currently `v2.x` MetroX); unseen majors log one `info` line
   (`"POP 4 frame sizes with firmware major vN, not seen before; continuing"`) without a serial and
   continue; non-matching / empty / mixed Y16 sizes stay refused regardless of firmware.
2. **Real-hardware check on Windows with a POP 4 (low — pending):** cannot run in the Linux pool
   sandbox; tracked in `docs/open-issues.md` §4.3 for the owner to run locally.
