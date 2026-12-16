# Review of PR #1: Revopoint MetroX driver (`crates/scancraft-driver-metrox`)

**Date:** 2026-12-16
**PR:** `Pixelplanet/scancraft#1` (`metrox-driver` -> `dev`, tip `2142bba`, 7 commits, 23 files, +4479/-0)
**Mergeability:** Cleanly ahead of `origin/dev` (`0` behind, `7` ahead; `origin/dev` at `4c1b677` is a direct ancestor, zero merge conflicts).

## Verdict: Merge after listed changes

**Do not merge as is**, but **do plan to merge after the author addresses the findings below.**

The overall contribution is strong and well-aligned with ScanCraft's driver architecture: clean trait implementation, honest capabilities and `NotImplemented` reasons, well-structured `MetroxLink` transport seam with simulator and replay links, read-only XU + standard UVC control surface (no HID / shell / laser writes), clean sole-author MIT provenance from `King1704G/sirgio-datum`'s `capture/` module, zero Windows dependencies (`rusb` is Linux-only), passing Linux and Windows MSVC workspace builds, and live `metrox_probe` evidence on real hardware (`v2.2.02.20260512|v101.8.8.0506`).

However, the review found **14 real issues (3 high, 6 medium, 5 low)** in the PR — including memory-safety/UB bugs in the `unsafe` libusb isochronous ring (`src/usb.rs`) and a reproducible panic during USB discovery on malformed descriptors (`src/uvc.rs`) — plus **ScanCraft-side prerequisites** that must land before `MetroxDriver` is registered in `apps/scancraft` or given a Windows link (most critically, guarding `RevopointDriver` on Windows so it never sends POP 4 shell/HID commands to a MetroX sharing VID/PID `2207:110C`).

---

## Ranked list of required changes (PR #1)

### High (must fix before merge)

1. **H1 — Use-after-free and aliasing UB on `StreamState` in `UsbLink`**
   - **Where:** `crates/scancraft-driver-metrox/src/usb.rs:121-129, 134-173, 301-314, 435-472, 498, 512-538`
   - **Why:**
     - *Use-after-free on failed cancel:* When `stop_stream()` finishes its 2 s cancel wait with `self.state.in_flight > 0`, `free_transfers()` (`usb.rs:307-313`) leaks `self.transfers` and `self.buffers` with `std::mem::forget`, **but leaves `self.state: Box<StreamState>` owned by `UsbLink`**. Every leaked `libusb_transfer.user_data` still points at `self.state`. Dropping `UsbLink` frees `StreamState` while transfers remain live (and closes the `DeviceHandle` with transfers in flight, violating libusb's API contract); calling `start_stream()` again lets old transfers mutate the new stream's `StreamState` (`in_flight`, `assembler`, `frames`).
     - *Aliasing UB (Stacked/Tree Borrows):* `UsbLink` owns `state: Box<StreamState>` (unique/`noalias`). `start_stream()` creates `user = (&mut *self.state) as *mut StreamState`, submits transfers storing `user`, and then mutates `self.state.in_flight += 1` (`usb.rs:471`), invalidating `user`. During `next_frame()` (`usb.rs:498`) and `stop_stream()` (`usb.rs:520`), `self.ctx.handle_events()` re-enters `transfer_done`, constructing `&mut *((*t).user_data as *mut StreamState)` while `&mut self` (and its `Box<StreamState>`) is live.
   - **Suggested fix:** Encapsulate per-stream state (`UnsafeCell<StreamState>` or `Box::into_raw`), `transfers`, and `buffers` in a heap-allocated `ActiveStream` struct. Never hold `&mut StreamState` across `libusb_submit_transfer` or `handle_events`. Free `ActiveStream` only when `in_flight == 0`; if cancel times out with `in_flight > 0`, leak the entire `ActiveStream` (state + transfers + buffers) and mark `UsbLink` poisoned so `start_stream` refuses reuse and `Drop` does not call `libusb_close` on live transfers.

2. **H2 — Unchecked `actual_length` (OOB read) and potential FFI-unwind abort in `transfer_done`**
   - **Where:** `crates/scancraft-driver-metrox/src/usb.rs:134-173` (lines `140-152`, `171`)
   - **Why:**
     - `std::slice::from_raw_parts((*t).buffer.add(i * PACKET_LEN), d.actual_length as usize)` (`usb.rs:152`) checks neither `i < PACKETS_PER_TRANSFER` nor `d.actual_length as usize <= PACKET_LEN` (`<= d.length`). A buggy host controller or kernel reporting `actual_length > PACKET_LEN` causes an out-of-bounds read (UB).
     - `state.in_flight -= 1` (`usb.rs:171`) can underflow (panicking in debug builds -> immediate process abort across `extern "system"`; wrapping to `usize::MAX` in release builds -> 2 s hang and permanent leak on stop).
   - **Suggested fix:** Clamp `n = ((*t).num_iso_packets as usize).min(PACKETS_PER_TRANSFER)`, validate `(d.actual_length as usize) <= PACKET_LEN` (count as error and `continue` if exceeded), use `state.in_flight = state.in_flight.saturating_sub(1)`, and wrap the callback body in `std::panic::catch_unwind` (or keep it provably panic-free).

3. **H3 — Index-out-of-bounds panic and cross-descriptor read on malformed USB descriptors in `uvc::find_y16_format`**
   - **Where:** `crates/scancraft-driver-metrox/src/uvc.rs:193, 205, 208, 223, 249`
   - **Why:**
     - Line `193` allows `record_len >= 3`, and line `205` immediately indexes `extra[pos + 3]`. **Reproduced live:** `find_y16_format(&[3, 0x24, 0x04])` panics (`index out of bounds: the len is 3 but the index is 3`).
     - Lines `208`, `223`, and `249` check bounds against `extra.len()` instead of `record_len` / `next_record_len`, so a short descriptor reads bytes from the following descriptor.
     - `find_y16_format` runs during `discover()` on every `2207:110C` USB device; its doc comment explicitly promises "never panics on malformed input".
   - **Suggested fix:** Require `record_len >= 21` before reading `bFormatIndex`/`guidFormat` on `0x04` and `next_record_len >= 9` before reading frame dimensions on `0x05`. Remove the dead `frames_for_current_format` logic (`uvc.rs:189, 241-257`). Add `&[3, 0x24, 0x04]` and short-record cases to `tests/spec_uvc.rs::malformed_descriptors_never_panic`.

---

### Medium (should fix before merge)

4. **M1 — `UsbLink::next_frame` loops forever when all transfers fail to resubmit (non-`NO_DEVICE` error)**
   - **Where:** `crates/scancraft-driver-metrox/src/usb.rs:165-172, 464-471, 481-509`
   - **Why:** If `libusb_submit_transfer` fails with any status other than `LIBUSB_TRANSFER_NO_DEVICE` (e.g. `IO`, `OVERFLOW`, `PIPE`, transient host-controller error), `in_flight` drops to `0` while `no_device` stays `false`. `next_frame()` never checks `self.state.in_flight == 0`: it returns `Ok(None)` forever while calling `cancel_all()` every 80 ms on dead transfers. Also, if a stall occurs before the first callback (`last_callback == None`), the 80 ms recovery never fires; and `start_stream` pushes a transfer into `self.transfers` (`usb.rs:465`) before checking whether `libusb_submit_transfer` succeeded (`usb.rs:466-469`).
   - **Suggested fix:** Return `Err(io::Error::other("all isochronous transfers ended"))` in `next_frame()` when `self.state.in_flight == 0`; free and omit a transfer if initial submission fails; document or arm a startup stall check if early stalls occur before callback 0.

5. **M2 — Unchecked UVC probe/commit transfer lengths and silent truncation in `UsbLink::read_file`**
   - **Where:** `crates/scancraft-driver-metrox/src/usb.rs:350-352, 425-432`
   - **Why:**
     - `start_stream` ignores the returned `usize` from `write_control`/`read_control` on PROBE/COMMIT (`usb.rs:425, 426, 432`). A short `GET_CUR` read leaves the request's `block[2]`/`block[3]` in place, silently passing validation with bogus `max_frame`/`max_payload`.
     - `read_file` treats `n > n2 - 4` as normal EOF (`return Ok(())` at `usb.rs:350-352`) instead of an error, silently returning truncated calibration data on a corrupt chunk header.
   - **Suggested fix:** Require `== uvc::PROBE_COMMIT_LEN` on all three probe/commit control transfers; return `io::Error::new(io::ErrorKind::InvalidData, ...)` when `n > n2 - 4` in `read_file`.

6. **M3 — `ReplayLink` resets `host_time_ms` to `0` on `start_stream`, causing `MetroxDevice` to drop frames on stream restarts**
   - **Where:** `crates/scancraft-driver-metrox/src/replay.rs:199-211, 243, 264`; `src/device.rs:276, 377-381`
   - **Why:** `MetroxDevice::link_thread` retains `last_time_ms` across stream restarts and skips every frame with `raw.host_time_ms <= last_time_ms`. `ReplayLink::start_stream` resets `next = 0` and `loop_count = 0`, so timestamps start over at `0` on every restart (unlike `SimLink`, which enforces monotonicity across restarts at `sim.rs:202-205`). **Reproduced live:** in `a_recorded_metrox_capture_passes_the_conformance_kit` (both on our 16-frame capture and in the PR body's 212-frame run), each check grew progressively slower as `link_thread` discarded seconds of replayed frames (`preview` 0.41 s -> `scan_stream` 2.26 s -> `pause_resume` 3.78 s -> `recording` 4.57 s -> `disconnect_after_errors` **4.93 s**, 70 ms shy of the 5.0 s timeout, vs `0.04 s` on `SimLink`). With `loops = false` or a shorter recording, restarting a stream hangs until timeout.
   - **Suggested fix:** Track a monotonic `base_time_ms` / `last_time_ms` across `start_stream` calls in `ReplayLink` (matching `SimLink`), and add a restart-monotonicity test in `tests/spec_links.rs`.

7. **M4 — `MetroxDevice::set_parameter` does not invalidate `settings_sent`; failed `start_scan` leaves recording state dirty**
   - **Where:** `crates/scancraft-driver-metrox/src/device.rs:518-536, 559-568`
   - **Why:**
     - `set_parameter(DepthExposure / DepthGain)` sends the control to the hardware without clearing or updating `self.settings_sent`. **Reproduced live:** `start_scan(General)` -> `set_parameter(DepthExposure(10_000))` -> `stop_scan()` -> `start_scan(General)` sends `[]` (zero controls), leaving the scanner stuck at 10,000 us instead of applying the General preset (5,007 us).
     - `start_scan` takes `self.recording`, opens `RawRecorder` (creating an empty file on disk), and sets `self.recording_files` before `self.attach(...)` succeeds (`device.rs:519-533`). If `attach` fails, the recording target is consumed and an empty file plus stale `recording_files` remain.
   - **Suggested fix:** Clear `self.settings_sent = None` (or update the changed field) in `set_parameter`; only store `self.recording_files` after `attach` succeeds (and drop/unlink an unused empty recording file on error, or pass the `RecordingTarget` into `attach` to open after `start_stream` succeeds).

8. **M5 — `CamParam::parse` silently accepts non-numeric / extra matrix values and zero dimensions**
   - **Where:** `crates/scancraft-driver-metrox/src/camparam.rs:77-83, 101-112, 177-190`
   - **Why:**
     - Line `177` uses `filter_map(|s| s.trim().parse::<f64>().ok())` and line `183` checks only `values.len() < N`. **Reproduced live:** `data: [ bogus, 2000., ... (12 numbers) ]` returns `Ok(...)`, silently skipping `"bogus"` and truncating extra elements (contradicting `CamParamError::Malformed`'s doc comment).
     - Line `179` computes `(rows * cols) as usize` without `checked_mul` (overflows on malicious `rows`/`cols`).
     - `width: "0"` or `height: "0"` is accepted and produces `inf`/`NaN` in `depth_intrinsics()` (`camparam.rs:102-103`, **reproduced live**).
   - **Suggested fix:** Parse every comma-separated token strictly with `collect::<Result<Vec<f64>, _>>()`, reject `values.len() != N` and non-finite numbers, use `rows.checked_mul(cols)`, and reject `width == 0 || height == 0` (and non-positive `fx`/`fy`).

9. **M6 — Silent static linking of LGPL-2.1 `libusb 1.0.27` on Linux conflicts with `ATTRIBUTION.md` and `README.md`**
   - **Where:** `crates/scancraft-driver-metrox/Cargo.toml:21-22`, `crates/scancraft-driver-metrox/README.md:71`, `apps/scancraft/ATTRIBUTION.md:37`
   - **Why:** `rusb 0.9.4` pulls `libusb1-sys 0.7.0`. When `libusb-1.0.pc` is absent (as in this pool sandbox and `packaging/cross/build_linux_tarball.sh`), `libusb1-sys` silently compiles and **statically links** its bundled `libusb 1.0.27` (`cargo:vendored=1`, `cargo:static=1`, `cargo:rustc-link-lib=static=usb-vendored`), which is **LGPL-2.1-or-later** (`libusb/COPYING`). `apps/scancraft/ATTRIBUTION.md:37` currently states *"No GPL/LGPL/AGPL dependency"*, and `README.md:71` implies `libusb-1.0-0-dev` is required to build. Windows builds are completely unaffected (`rusb` is Linux-only), and the Linux `scancraft` binary is unaffected until `apps/scancraft` depends on this crate, but the Linux packaging/licensing policy must be explicit before wiring it into the app.
   - **Suggested fix:** Document `libusb`'s LGPL-2.1-or-later licence and dynamic-vs-vendored linking behaviour accurately in `crates/scancraft-driver-metrox/README.md`, and before registering in `apps/scancraft`, update `apps/scancraft/ATTRIBUTION.md` and install `libusb-1.0-0-dev` in `build_linux_tarball.sh` (preferring dynamic linking against system `libusb-1.0.so` or documenting static LGPL-2.1 compliance + shipping `COPYING`).

---

### Low (cleanup / polish)

10. **L1 — Minor panic / edge cases in `frame.rs`, `replay.rs`, and `metrox_probe.rs`**
    - `crates/scancraft-driver-metrox/src/frame.rs:215` & `examples/metrox_probe.rs:292`: `sort_by(|a, b| a.partial_cmp(b).unwrap())` panics on `NaN` `scale_mm`; use `f32::total_cmp` (as already used in `tests/spec_links.rs:272`).
    - `crates/scancraft-driver-metrox/src/frame.rs:244`: `depth_to_gray` divides by `far_mm - near_mm` without guarding `far_mm <= near_mm`.
    - `crates/scancraft-driver-metrox/src/replay.rs:380`: `times.windows(2).map(|w| w[1] - w[0])` panics on non-monotonic `cap.log` timestamps; use `saturating_sub`.
    - `crates/scancraft-driver-metrox/src/replay.rs:52`: matches any `*.y16` file rather than `f_*.y16` as documented.

11. **L2 — Dead code and 7 `cargo clippy` warnings**
    - Dead code: `src/uvc.rs:189, 243-256` (`frames_for_current_format` is never read) and `src/replay.rs:319-338` (entire first `for line` loop in `parse_cap_log` is discarded and overwritten at line `364`).
    - 7 clippy warnings from `cargo clippy --release -p scancraft-driver-metrox --all-targets`: `camparam.rs:188` (`manual_memcpy`), `replay.rs:125` (`len_without_is_empty`), `replay.rs:352` (`manual_strip`), `uvc.rs:246` (`collapsible_match`), `tests/spec_frame.rs:129` (`unnecessary_cast`), `tests/spec_uvc.rs:99` (`useless_vec`), `examples/metrox_probe.rs:272` (`unnecessary_unwrap`).

12. **L3 — `is_metrox_y16` checks `||` instead of `&&` and `usb.rs` hardcodes `Y16_FORMAT_INDEX = 2`**
    - **Where:** `crates/scancraft-driver-metrox/src/uvc.rs:268-273`, `src/usb.rs:423`
    - **Why:** The doc comment says "800x600 and 1600x1200" while the code uses `||`. Requiring both `800x600` and `1600x1200` (still disjoint from POP 4) matches the comment and reduces false positives against generic 800x600 UVC cameras. Recording the `Y16Format::format_index` found during `open()` instead of hardcoding `2` also protects against firmware descriptor reordering.

13. **L4 — Stale docs after commit `2142bba` and dangling references**
    - `docs/guides/bringup-metrox.md:56, 62` cite `PR_DRAFT.md` (not in repo); line `10` says `Branch: agent/metrox-driver` (PR branch is `metrox-driver`); lines `42, 63, 86`, `crates/scancraft-driver-metrox/README.md:139`, and `docs/README.md:31` still say `metrox_probe` has not been run on hardware / *"the author has no MetroX"*, contradicting commit `2142bba` and the live `metrox_probe` run posted on the PR.
    - `docs/protocol/metrox.md:149` still lists exposure range `1..15000 us` without documenting firmware `v2.2.02`'s `GET_MAX = 0` quirk (`link.rs:63-66`).
    - `crates/scancraft-driver-metrox/src/replay.rs:13` references nonexistent `tests/spec_replay.rs` (tests are in `tests/spec_links.rs`).

14. **L5 — Minor `device.rs` cleanup & real-hardware conformance timeout note**
    - `crates/scancraft-driver-metrox/src/device.rs:277`: `frame_index` is an `AtomicU64` despite being local to `link_thread` (a plain `u64` suffices).
    - `scancraft-driver`'s conformance kit defaults to `frame_timeout = 5 s` (`crates/scancraft-driver/src/conformance.rs:171`), whereas a real MetroX needs 7–9 s for its first frame. `README.md` / `docs/guides/bringup-metrox.md` should note `--frame-timeout-ms 15000` (or `frame_timeout: Duration::from_secs(15)`) for real-hardware conformance runs.

---

## Detailed Check Results (Areas 1–8)

### 1. Fit with ScanCraft's driver contract
- **Traits & contract:** `MetroxDriver` (`id = "metrox"`) and `MetroxDevice` implement `ScannerDriver` / `ScannerDevice` cleanly against `docs/guides/adding-a-scanner.md` and `crates/scancraft-driver-template`.
- **Honest capabilities (`src/device.rs:224-262`):** Declares `FullFieldHd` + `Feature` + `General`/`Dark` as `Available`; `CrossLines`, `ParallelLines`, `Marker`, `Color` as `NotImplemented` with accurate reasons; `has_rgb_camera: false`, `has_imu: false`, `manual_exposure: true`, `camera_control: Vec::new()` (all `Live`, matching `link_thread`'s between-frame control application). Unsupported `DeviceParam` variants return `DriverError::InvalidParameter`.
- **Transport seam (`src/link.rs`):** Folding control + media into blocking `MetroxLink` owned by `link_thread` is well-justified because UVC control requests share interface 0 and must run between frames.
- **Recording & stop/disconnect:** `set_recording` / `RawRecorder` / `recording_info` write raw frames (both frames of each pair) in `MTRX` records (`metrox-y16-v1`) alongside `camparam.yaml`. `stop_preview` / `stop_scan` share one stream and close it when neither consumer remains; `disconnect` is idempotent and restores connect-time exposure/gain. See **M3** and **M4** for the restart/state bugs found here.

### 2. Build and tests on Linux
All workspace commands ran on commit `2142bba` (`review-pr-1` worktree) on Linux x86-64, Rust 1.99.1 (`CARGO_TARGET_DIR=/home/agent/target-pr1`):

- `cargo build --release --workspace` — **PASS** (`5m 42s`, 0 warnings in `scancraft-driver-metrox`).
- `cargo test --release --workspace --no-fail-fast -- --skip discovery` — **PASS**:
  ```text
  TOTAL: 1360 passed; 0 failed; 41 ignored; 4 filtered out
  ```
  (Notable suites: `scancraft` 489 passed / 20 ignored; `scancraft-align` 89+6; `scancraft-mesh` 167; `scancraft-driver-revopoint` 111+4; `scancraft-driver` 38 + 1 doctest; `scancraft-driver-template` 5; `scancraft-driver-metrox` 43.)
- `cargo test --release -p scancraft-driver-metrox -- --nocapture`:
  - Without env vars: `conformance` 3, `spec_camparam` 7, `spec_frame` 12, `spec_links` 11, `spec_uvc` 10 -> **43 passed, 0 failed** (4 real-data tests printed `skipped` and passed).
  - With a 16-frame synthetic capture (`SCANCRAFT_METROX_DATA` + `SCANCRAFT_METROX_CAMPARAM`): **43 passed, 0 failed**, all 4 replay/camparam tests active, conformance 11/11 passed on both `metrox-sim` and `metrox-replay` (exposing **M3**: `disconnect_after_errors` took `4.93 s` on replay vs `0.04 s` on sim).
- `cargo run --release -p scancraft-driver-metrox --example metrox_probe -- --sim --frames 5` — **PASS** (`5/5 frames`, `2.68 fps`, `median 250.0 mm`, `RESULT: PASS`, `clean stop`).
- `cargo run --release -p scancraft-driver-metrox --example metrox_probe -- --replay /tmp/metrox-synth-replay --frames 5` — **PASS** (`5/5 frames`, `2.70 fps`, `median 250.0 mm`, `RESULT: PASS`, `clean stop`).
- `cargo run --release -p scancraft-driver --example conformance -- --driver mock` — **PASS** (`11 passed, 0 failed, 0 skipped`). Note: `metrox` is not registered in `crates/scancraft-driver/examples/conformance.rs`.
- `cargo clippy --release -p scancraft-driver-metrox --all-targets` — **7 warnings** (listed in **L2**).
- Scratch bug reproducer against `scancraft-driver-metrox` — empirically confirmed **H3**, **M4**, and **M5**:
  ```text
  thread 'main' panicked at crates/scancraft-driver-metrox/src/uvc.rs:205:44:
  index out of bounds: the len is 3 but the index is 3
  1. find_y16_format(&[3, 0x24, 0x04]) panicked = true
  2. CamParam::parse with 'bogus' + 12 numbers = true
  3. CamParam width=0 -> fx=inf, cx=inf
  4. sets sent on 2nd start_scan(General) after manual override to 10000us = []
  ```

### 3. Windows build
Verified on Linux using ScanCraft's cross-build tooling (`packaging/cross/build_windows.sh`, `cargo-xwin 0.24.2`, pinned MSVC SDK `10.0.26100` & CRT `14.44.17.14`, static CRT `-C target-feature=+crt-static`):

- `cargo check --target x86_64-pc-windows-msvc -p scancraft-driver-metrox --all-targets` — **PASS** (`15.30 s`, 0 warnings). `cargo tree --target x86_64-pc-windows-msvc -p scancraft-driver-metrox` confirms **no `rusb` or `libusb1-sys`** in the Windows dependency graph.
- `SCANCRAFT_ACCEPT_MSVC_LICENSE=1 SKIP_INSTALLER=1 packaging/cross/build_windows.sh` — **PASS** (`744 s` cold incl. `7m 35s` SDK/CRT download). Built `scancraft.exe`, `mode_check`, `live_scan`, `stream_probe`, `merge_ply`, `solid_ply`, and `scancraft-0.3.0-windows-x64.zip`. All PE checks passed with zero warnings (PE32+, Windows GUI, static CRT, `.rsrc`, 7 icon frames, commit `2142bba4...` embedded).
- `cargo-xwin build --release --workspace --target x86_64-pc-windows-msvc` and `cargo-xwin build --release -p scancraft-driver-metrox --examples --target x86_64-pc-windows-msvc` — **PASS** (`5m 30s` + `12.14 s`). `llvm-objdump -p metrox_probe.exe` confirms imports are strictly Windows system DLLs (`KERNEL32.dll`, `ntdll.dll`, `api-ms-win-core-synch-l1-2-0.dll`, `bcryptprimitives.dll`) with zero libusb or dynamic CRT imports.
- **Could not run:** Inno Setup installer under Wine (`SKIP_INSTALLER=1`, no Wine/libfontconfig1 installed), executing Windows binaries on real Windows, or testing a Windows Media Foundation MetroX link (not yet implemented).

### 4. App integration & discovery conflict (scanner safety)
**Not wired into `apps/scancraft` yet** (intentionally left out of PR #1). What is needed before a user can scan with a MetroX in the app:

1. **CRITICAL SCANNER SAFETY — Windows `2207:110C` discovery/connect conflict (ScanCraft-side fix required in `scancraft-driver-revopoint`):**
   - Confirmed in `crates/scancraft-driver-revopoint/src/driver.rs:48-50, 75-103` and `crates/scancraft-driver-revopoint/src/usb/windows.rs:49-51, 95-115, 177-182, 218-257`:
     - Both POP 4 and MetroX share VID/PID `2207:110C`, product `"REVO_PRODUCT"`, depth camera on `MI_00`, UVC extension unit GUID `C2211A6D-787E-3C4A-AC06-7E434B676F9A`, and HID interface `MI_04`.
     - Today on Windows, `RevopointDriver::discover()` lists **every** `2207:110C` `MI_00` camera (as `"Revopoint POP 4"` or `"Revopoint scanner"`), and `RevopointDriver::connect()` calls `usb::windows::open()`, which opens `MI_00`, `KsXu`, and `HidCommands` (`MI_04`) and **immediately starts sending POP 4 root shell commands (`zx_cmd.cgi`, `rk_preisp` register writes)**!
     - **Required fix before enabling MetroX on Windows (and urgently recommended on `dev` anyway):** In `crates/scancraft-driver-revopoint/src/usb/windows.rs`, verify the device is actually a POP 4 in **both** `list()` and `open()` *before* opening HID `MI_04` or writing XU selector 7 — specifically by checking Media Foundation's supported Y16 frame sizes (`IMFMediaType` / `MF_MT_FRAME_SIZE`: POP 4 offers `640x512` / `640x1024` / `640x2560` / `1920x512` / `2560x1024`; MetroX offers `800x600` / `1600x1200` / etc. — completely disjoint), corroborated by serial model code `"0E1"` and read-only XU selector 6 firmware string (`v5.x` vs `v2.x`). Reject non-POP-4 cameras with a clear error.
2. **Hardcoded POP 4 presets in `apps/scancraft/src/scan_modes.rs:202-207`:**
   - On connect, `apps/scancraft/src/app.rs:1976-1977` sets `min_mm = 180.0`, `max_mm = 400.0` from `conn.info.recommended_distance_range_mm`, then **immediately calls `self.apply_preset()`** (`app.rs:1985`).
   - `scan_modes::preset(FullFieldHd, object)` hardcodes POP 4's `full_field_preset` (`3000 us / gain 1 / 250..500 mm` for General; `5400 us / gain 4 / 250..500 mm` for Dark), **overwriting MetroX's 180–400 mm window with 250–500 mm**! That would clip out objects at 180–250 mm (the middle of MetroX's working range — the author's bust is at 216 mm and lighter at 236 mm). `scan_modes::preset` must become driver-aware (or use `ScannerCapabilities`/driver presets + respect `recommended_distance_range_mm`).
   - Also check `apps/scancraft/src/ui_panels.rs:2364-2369`: exposure slider allows up to `20.0 ms` (MetroX max is `15.0 ms`) and gain slider caps at `10` (MetroX supports `1..=15`, though General=1 / Dark=8 fit within 1..=10).
3. **Driver registration & `--replay-pass`:**
   - Add `scancraft-driver-metrox.workspace = true` to `apps/scancraft/Cargo.toml` and `registry.register(Arc::new(MetroxDriver::new())).await;` in `apps/scancraft/src/app.rs:957`.
   - Add a `"metrox-y16-v1"` decoder arm in `apps/scancraft/src/replay.rs:566-578` (ideally backed by an offline stream-decoding helper in `scancraft-driver-metrox` that reads `MTRX` records, parses `camparam.yaml`, and applies `PAIR_WINDOW_MS` filtering to match live delivery).
   - Check first-frame startup patience (7–9 s) in preview/scan UI so no premature stall warning fires while the MetroX DSP warms up.

### 5. Safety and quality of the USB code
- **Memory safety / `unsafe` audit (`src/usb.rs`):** Found **H1** (UAF + aliasing UB on `StreamState`), **H2** (unchecked `actual_length` + `in_flight` underflow / FFI-unwind), **M1** (infinite loop when `in_flight == 0`), and **M2** (unchecked probe/commit lengths + silent file truncation).
- **Complete control-transfer audit of `src/usb.rs`:** Every control transfer sent by the crate was checked:
  - Standard USB `GET_DESCRIPTOR` (`list`, `open`): device/config descriptors, serial string.
  - Standard UVC VideoControl on IF 0: `GET_MIN`/`GET_MAX`/`GET_CUR`/`SET_CUR` on CT unit 1 sel 2 (AE mode = 1 manual) and sel 4 (exposure), PU unit 2 sel 4 (gain).
  - Standard UVC VideoStreaming on IF 1: PROBE `SET_CUR`/`GET_CUR` (`0x0100`), COMMIT `SET_CUR` (`0x0200`), `SET_INTERFACE(1, alt 1 / alt 0)`.
  - UVC Extension Unit 4 (IF 0):
    - Selector 6: `GET_LEN` / `GET_CUR` (read-only firmware string).
    - Selectors 1 & 2: `GET_LEN`, `SET_CUR` sel 1 (open/close file path), `GET_CUR` sel 2 (read file chunks) — read-only file channel.
    - Selector 14: `GET_LEN`, `SET_CUR` (`[0x18, 0x09, ...]`, property ID `0x0918`), `GET_CUR` — read-only depth-unit property query.
  - **Confirmed safe:** HID interface 4 is never claimed or written; no shell execution, no XU selector 7, no laser/projector commands, no flash writes; exposure/gain are restored on disconnect. (Minor precision note: the PR summary says "no vendor commands, only UVC and a read-only extension-unit file channel" — XU sel 14 is technically a read-only vendor property query and XU sel 6 a firmware read, both clearly documented in `usb.rs` and `metrox.md`.)

### 6. Licence and provenance
- **Sirgio Datum (`github.com/King1704G/sirgio-datum`):**
  - Inspected via GitHub API and full git clone. While the top-level repository is `GPL-3.0`, **`capture/` is explicitly MIT-licensed** (`capture/LICENSE` = MIT; `capture/metrox_cap.c:1` header: `SPDX-License-Identifier: MIT (capture/ is MIT so other projects can reuse the driver; the app is GPL-3.0)`).
  - `King1704G` (`Sirgio Labs <132782900+King1704G@users.noreply.github.com>`) is the **sole contributor** to `King1704G/sirgio-datum` (all 3 commits) and the author of PR #1, so they hold sole copyright and can relicense their own code and protocol notes under ScanCraft's `MIT OR Apache-2.0`.
  - Side-by-side comparison of `capture/metrox_cap.c` and `src/usb.rs` / `src/uvc.rs` confirms a clean Rust rewrite of the author's own protocol/ring/stall-recovery code; no third-party code appears copied (`Jason8-/Revopoint-MetroX-Linux-Utility` is only cited in docs for why HID/register laser commands are omitted).
- **Dependencies & `Cargo.lock`:** Only `rusb 0.9.4` (MIT) and `libusb1-sys 0.7.0` (MIT wrapper) are added, gated under `[target.'cfg(target_os = "linux")'.dependencies]`. However, see **M6** regarding `libusb1-sys`'s silent static fallback to bundled **LGPL-2.1-or-later** `libusb 1.0.27` when `libusb-1.0-dev` is absent on Linux. (`cargo-deny` / `cargo-audit` were not installed in this sandbox.)

### 7. Repo rules
- **Privacy & hygiene:** Clean — no real device serial numbers, no personal names/emails, no real `camparam.yaml` (only synthetic round-number fixtures `SIM-0000` / `TEST000000000001`), no raw captures, no binaries. `metrox_probe` explicitly redacts the serial (`serial: present (not shown)`).
- **Optional real-data tests:** All 4 tests guarded by `SCANCRAFT_METROX_DATA` / `SCANCRAFT_METROX_CAMPARAM` print `skipped` and pass cleanly when unset.
- **Docs & style:** `docs/README.md` updated in the right table; code style matches workspace conventions (modulo the 7 clippy warnings in **L2** and stale doc references in **L4**).

### 8. What we can test without a MetroX
- **Today (no hardware, no data):** `SimLink` (`metrox-sim`) exercises the full 11/11 conformance kit and `metrox_probe --sim`.
- **With a recording:** `ReplayLink` (`metrox-replay:<folder>`) replays `f_<W>x<H>_<n>.y16` + `cap.log` + `camparam.yaml` with recorded timing through `MetroxDevice` and the conformance kit (tested here with a synthetic 16-frame capture).
- **Sharing a real capture as a `testdata` release asset (`testdata/README.md`):** Yes — a short (e.g. 20–50 frame) mode-1 capture of a neutral object (like the plaster bust) fits ScanCraft's pre-release asset model (`testdata-metrox-v1`, SHA-256 in `testdata/sets.txt`, fetched via `tools/testdata/fetch.sh`, never committed to git). **Important:** before packing a release asset, replace `deviceID` (appears twice in `camparam.yaml`) with a placeholder so no real device serial is published. Once `--replay-pass` supports `metrox-y16-v1`, a recorded `.scancraft` pass can also be included for tracking/pose-replay regression testing like `usb-pop4-v1`.

---

## What remains unverified
- **Real MetroX hardware:** Neither `src/usb.rs` nor `ConformanceOptions::gentle()` (with `--frame-timeout-ms 15000`) was run on a real scanner by this review (the author's PR comment provides one passing 30-frame `metrox_probe` run on Linux / firmware `v2.2.02.20260512|v101.8.8.0506`; real-hardware unplug, stall recovery, live exposure/gain switching, and multi-start/stop cycles remain unverified).
- **Windows runtime & Windows USB link:** Cross-compilation and PE checks passed for `x86_64-pc-windows-msvc`, but no Windows binary was executed, Inno Setup was not run (`SKIP_INSTALLER=1`), and the Windows Media Foundation MetroX link does not exist yet.
- **End-to-end app scanning:** Tracking, fusion, Clean/Align/Mesh, and `--replay-pass` on MetroX frames are not wired or tested yet.

---

## Draft PR comment (for the maintainer)

> Thanks a lot for contributing the MetroX driver — and for the thorough protocol notes, simulator/replay links, and the follow-up hardware run with `metrox_probe`!
>
> The architecture fits ScanCraft's driver contract very cleanly (honest capabilities/`NotImplemented` reasons, `MetroxLink` seam, read-only XU + standard UVC controls, and clean Windows cross-compilation with zero `libusb` dependency on Windows). We also checked provenance against `sirgio-datum` (`capture/` is MIT and you're the sole contributor), and the full Linux workspace (`cargo build/test --release --workspace`: 1360 passed, 0 failed) and Windows MSVC cross-build (`build_windows.sh` + `cargo-xwin`) both pass.
>
> Before we merge, could you address a few bugs we found in review?
>
> **Must-fix (safety / panics):**
> 1. **`src/usb.rs` `StreamState` lifetime & aliasing UB:** When `stop_stream()` times out cancelling transfers, `free_transfers()` leaks `transfers` and `buffers` but leaves `self.state: Box<StreamState>` owned by `UsbLink`, so dropping or restarting `UsbLink` can use-after-free `user_data` (and close the handle with transfers in flight). Also, mutating `self.state` while transfers hold raw pointers into `Box<StreamState>` violates Rust's `noalias` rules. Wrapping per-stream state (`UnsafeCell<StreamState>` / `Box::into_raw`), transfers, and buffers into a single per-stream allocation leaked together on failed cancel (and poisoning the link) fixes both.
> 2. **`src/usb.rs` `transfer_done` bounds & FFI unwind:** Please check `i < PACKETS_PER_TRANSFER` and `d.actual_length as usize <= PACKET_LEN` before `from_raw_parts`, use `saturating_sub(1)` for `in_flight`, and guard against panics unwinding across `extern "system"`.
> 3. **`src/uvc.rs` panic on malformed descriptors:** `find_y16_format(&[3, 0x24, 0x04])` panics at `uvc.rs:205` (`record_len >= 3`, then indexes `extra[pos + 3]`), and lines 208/223/249 check `extra.len()` instead of `record_len`. Please check `record_len >= 21` / `next_record_len >= 9`, drop the dead `frames_for_current_format` branch, and add that case to `malformed_descriptors_never_panic`.
>
> **Should-fix:**
> 4. **`src/usb.rs` `next_frame` / `start_stream` / `read_file`:** Return an error in `next_frame()` if `in_flight` reaches `0` (non-`NO_DEVICE` resubmit failure currently loops forever), verify the returned lengths on all three UVC probe/commit control transfers (`usb.rs:425-432`), and return `InvalidData` instead of clean EOF when `n > n2 - 4` in `read_file` (`usb.rs:350`).
> 5. **`src/replay.rs` monotonic timestamps across restarts:** `ReplayLink::start_stream` resets `host_time_ms` to `0`, so `MetroxDevice::link_thread` drops frames until the clock catches up past the previous stream (making `disconnect_after_errors` in replay conformance take ~5 s instead of 0.04 s, and risking hangs on short/non-looping captures). Keeping a monotonic offset like `SimLink` fixes it.
> 6. **`src/device.rs` `settings_sent` & failed-start recording:** `set_parameter` doesn't invalidate `settings_sent`, so a subsequent `start_scan` with the same preset skips restoring the preset. Also, opening `RawRecorder` before `attach` succeeds leaves an empty file and stale `recording_files` if `start_stream` fails.
> 7. **`src/camparam.rs` strict matrix & size validation:** `filter_map` currently ignores non-numeric tokens when >= 12 numbers exist and truncates extra values; `rows * cols` can overflow; `width == 0` / `height == 0` produces `inf`/`NaN` intrinsics.
> 8. **Small cleanups:** `f32::total_cmp` in `frame.rs:215`/`metrox_probe.rs:292`, `saturating_sub` in `replay.rs:380`, dead loop in `replay.rs:319-338`, the 7 `clippy` warnings (`cargo clippy --release -p scancraft-driver-metrox --all-targets`), and refreshing the docs (`bringup-metrox.md` mentions `PR_DRAFT.md` and still says `metrox_probe` hasn't run on hardware; `metrox.md:149` can note the `v2.2.02` `GET_MAX = 0` quirk; `README.md:71` can note that `libusb1-sys` falls back to statically linking LGPL-2.1 `libusb` if `libusb-1.0-dev` is absent).
>
> On our side, before wiring `MetroxDriver` into `apps/scancraft` (and before any Windows link), we'll guard `RevopointDriver` on Windows so it checks Y16 frame sizes / model code before touching a `2207:110C` camera (so a MetroX can never receive POP 4 shell/HID commands), make `scan_modes::preset` driver-aware (right now it would overwrite MetroX's 180–400 mm window with the POP 4's 250–500 mm), add the `metrox-y16-v1` `--replay-pass` arm, and document/configure `libusb` linking in `ATTRIBUTION.md` and the Linux tarball script.
>
> If you're happy to share a short sanitized mode-1 capture (with `deviceID` in `camparam.yaml` replaced by a placeholder), we'd also love to host it as a `testdata` pre-release asset so CI/pool runs can exercise `ReplayLink` continuously without hardware.
