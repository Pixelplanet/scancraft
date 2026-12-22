# MetroX driver (PR #1): compile against `dev` and the 2026-12-16 review points (2026-12-20; run 2 review follow-up 2026-12-21, section 5)

Branch `agent/j-20261221-160916-9949` on top of `agent/metrox-pr1` (the PR branch, `origin/dev`
already merged there). Scope: `crates/scancraft-driver-metrox` (plus one field in
`crates/scancraft-driver/src/conformance.rs`, point 9), `docs/protocol/metrox.md`,
`docs/guides/bringup-metrox.md`, the crate README. The contributor's code and style are kept;
each commit is one review point (or two related ones). No MetroX hardware exists on the
maintainer side, so everything is checked with the crate's simulator, replay link and unit
tests; what that cannot cover is listed in section 4.

## 1. Compile against the current `scancraft-driver` API

`cargo check -p scancraft-driver-metrox` failed on the fields and variants the driver API
gained since the PR was opened. What each new item was filled with, and why:

| API addition | What the MetroX driver returns | Why |
| --- | --- | --- |
| `ModeSupport.info` | `Some(ModeText)` per mode, sourced from `docs/protocol/metrox.md`: Full-field HD "structured-light depth, 180-400 mm working range", Feature tracking available, Cross/Parallel Lines `NotImplemented` with the reason (vendor register commands over HID, which this driver does not send), the General/Dark object presets with their exposure/gain | the field wants the human-readable mode text the app shows; the numbers are the ones the protocol notes measured on the author's scanner |
| `ScannerCapabilities.color_off` | empty vector | the colour camera is not read (`has_rgb_camera: false`, the contributor's choice); there is no colour-off command to offer |
| `ScannerCapabilities.laser_settings` | empty vector | laser modes are `NotImplemented` (no HID vendor commands); there are no laser settings |
| `ScannerCapabilities.laser_exposure_auto` | empty vector | same reason |
| `PreviewFrame.distance_samples_mm` | `decoded.depth.distance_samples_mm()` | the POP 4 driver fills the field from the decoded depth frame the same way; the MetroX depth frame carries per-pixel distances, so the samples come from there |
| `DeviceParam::LaserExposure(_)` | refused with the same `InvalidParameter` "not supported" error as every other parameter the MetroX lacks | the scanner has no laser; the match arm joins the existing unsupported-parameter arm |

Commit `7737e4a`.

## 2. The review points

### Point 1 - stream state ownership (`src/usb.rs`, commit `ef0a368`)

`start_stream` handed transfers a raw pointer taken from `&mut *self.state` and then kept
writing through the `Box` (aliasing UB under Stacked Borrows), and a timed-out cancel leaked
the transfers while the link was reused. Now one heap allocation per stream - callback state,
transfers and buffers together (`struct Stream`) - is owned through `Box::into_raw`:

- transfers are built **unsubmitted**, the allocation is handed to the raw pointer, and only
  then submitted through it; from the moment a transfer is live the raw pointer is the only
  way in;
- no reference into the stream is held across a `handle_events` call (the libusb callbacks
  only run inside `handle_events` on the owning thread);
- when a cancel times out, the **whole allocation is leaked** and the link is marked
  `unusable`, so a new stream can never reuse memory the old transfers still write into;
  `start_stream` refuses on such a link.

### Point 2 - a dead stream that never reports (`src/usb.rs`, commit `ef0a368`)

The transfer callback now checks the resubmit result: a failed resubmit counts as a
transfer-level error, and `LIBUSB_ERROR_NO_DEVICE` marks the device gone (an unplug can
surface as status `ERROR` with the resubmit returning `NO_DEVICE`). The stream is marked dead
when `in_flight` reaches 0, so `next_frame` returns an error instead of `Ok(None)` forever.
The bookkeeping is split out as `StreamState::finish_transfer(status, resubmit_result)` -
pure logic, unit-tested without libusb (5 tests in `src/usb.rs`: resubmit error codes, the
NO_DEVICE path, the dead flag at `in_flight == 0`, no dead flag while stopping, error
counting).

### Point 3 - `find_y16_format` out of bounds (`src/uvc.rs`, commit `388623f`)

Rewritten as a single pass over descriptor records **sliced to their own `bLength`**: every
field (`bFormatIndex`, `guidFormat`, `bFrameIndex`, `wWidth`, `wHeight`) is read only when the
record is long enough, a new format descriptor completes the previous format's frame list, and
the first Y16 format wins as before. `find_y16_format(&[3, 0x24, 0x04])` no longer panics and
a short record cannot read into the next one. Added to `malformed_descriptors_never_panic`
plus per-field truncation cases in `tests/spec_uvc.rs` (verified failing on the old code). The
dead `frames_for_current_format` collection went away with the rewrite.

### Point 4 - `settings_sent` goes stale (`src/device.rs`, commit `14fdf66`)

- a successful `DepthExposure` / `DepthGain` in `set_parameter` now updates the remembered
  pair, so a later `start_scan` with the preset values resends them;
- a failed attach that carried settings **invalidates** the pair (the gain write may have gone
  through before the exposure write failed);
- each successful write in the attach marks the settings as changed, so a halfway-written pair
  is still restored at disconnect.

New `tests/spec_device.rs` drives `MetroxDevice` through a link double (delegates to `SimLink`,
records every control write, can fail one injected write, custom camparam/serial): the manual
exposure is resent as the preset at the next start, a failed exposure write invalidates the
sent pair, and a gain written before a failed exposure is restored at disconnect - all three
verified failing on the old code.

### Point 5 - serial number in recordings (`src/camparam.rs`, `src/device.rs`, commit `570dc5b`)

`recording_info` handed out the raw `camparam.yaml` with the real `deviceID`. The stored copy
is now redacted at connect (`camparam::redact_serial`: `deviceID` lines emptied, occurrences
of the link's serial blanked, CRLF-safe - the same idea as the POP 4 driver's
`calibration::redact_serial`); parsing still uses the original bytes. Tests cover the
redaction (including CRLF and a `camparam.yaml` holding a deviceID) and a device-level
`recording_info` check lives in `tests/spec_device.rs`.

### Point 6 - defensive transfer reads (`src/usb.rs`, commit `ef0a368`)

`num_iso_packets` and `actual_length` are clamped before `from_raw_parts` (and a null buffer
is skipped), the probe/commit control transfers check their byte counts, and `read_file`
returns `InvalidData` on a bad chunk header instead of treating it as a clean end of file.

### Point 7 - replay restart drops frames (`src/device.rs`, `src/replay.rs`, commit `a70da1b`)

`ReplayLink` restarts `host_time_ms` at 0 on every `start_stream` while the device's link
thread kept `last_time_ms`, so after a restart every frame was skipped as "time did not
advance" until the replayed clock caught up. A stream start now resets `last_time_ms` (and
`last_sent_ms` as before) - right for every link: the USB and sim clocks keep advancing, a
replay starts a new epoch. Also: the median frame interval uses `saturating_sub` (out-of-order
`cap.log` times cannot underflow) and `parse_cap_log` lost its dead first parsing loop. (Run 1
left the position-based time matching open; run 2 fixed it - see the last paragraph here and
section 5, finding 5.)

Test `a_replay_restart_does_not_drop_frames` (in `tests/spec_device.rs`) plays a synthetic
capture through `MetroxDevice` and asserts the first frame after a restart is the playback's
first frame; it fails on the old code. Measured end to end on the replay conformance run with
a synthetic 40-frame capture (section 3): **17.36 s without the reset vs 4.44 s with it**,
the restart-affected checks going from ~5 s (frame timeout) each to 0.05-0.9 s.

The remaining part of the point - `cap.log` times matched to frame files by position - was
left open in run 1 and is fixed in run 2 (section 5, finding 5): the times are now matched by
frame number.

### Point 8 - camparam rejects bad input (`src/camparam.rs`, commit `570dc5b`)

The parser now rejects as `Malformed` what it silently fixed before: a non-numeric or
non-finite data token (skipped), extra values (truncated), `rows * cols` overflowing u32
(4 * 1073741827 wrapped to 12 and was accepted), a non-numeric `rows`/`cols`, and a
width/height of 0 or an unreadable one (0 would divide by zero in `depth_intrinsics`).
Verified against the old parser: all six inputs were accepted before, all are `Malformed`
now; tests in `tests/spec_camparam.rs`.

### Point 9 - docs and tidy-up (commit `f5094ca`)

- `bringup-metrox.md`: the `PR_DRAFT.md` references dropped (the file was never in the repo)
  and the hardware wording corrected - the author's MetroX ran Sirgio Datum (phases 0-2);
  what is missing is a run of this crate's code, and the maintainers have no MetroX.
- `metrox.md` section 9: the `GET_MAX = 0` quirk documented (firmware v2.2.02 reports
  exposure GET_MIN = 1 / GET_MAX = 0 / GET_CUR = 5007; the driver falls back to the measured
  1..=15000 us range).
- README: notes that `libusb1-sys` builds its bundled LGPL-2.1 libusb statically when
  pkg-config finds no system libusb (observed in this sandbox:
  `rustc-link-lib=static=usb-vendored`, libusb 1.0.27).
- `replay.rs`: doc citation fixed (`tests/spec_links.rs`, not `tests/spec_replay.rs`),
  `is_empty` added next to `len`; the dead code named in the review (`parse_cap_log`'s first
  loop, `uvc.rs` `frames_for_current_format`) went away with the point 7 and point 3 commits.
- `ConformanceOptions::gentle()` (`crates/scancraft-driver/src/conformance.rs`): frame timeout
  raised 5 s -> 15 s so a device whose first frame takes 7-9 s (the MetroX) does not fail the
  kit; struct syntax also clears the field-reassign-with-default lint.
- Clippy: `metrox_probe`'s unwrap-after-`is_some`, `spec_frame`'s same-type cast,
  `spec_uvc`'s useless `vec!` fixed.

## 3. Verification

All run in this sandbox (Linux x86_64, rustc 1.99.1), no scanner attached. Run 2 (2026-12-21,
after the review fixes of section 5) reran every check; the numbers below are run 2's.

| Check | Result |
| --- | --- |
| `cargo test --release -p scancraft-driver-metrox` | 63 passed, 0 failed (8 suites: lib 7, conformance 3, camparam 12, device 6, frame 12, links 12, uvc 11) |
| `cargo test --release -p scancraft-driver` | 63 + 1 passed, 0 failed |
| `cargo test --release --workspace -- --skip discovery` | **82 suites, 1941 passed, 0 failed, 58 ignored** (the ignored are the hardware- and data-gated tests). Summary lines: `test result: ok. 62 passed; 0 failed; 0 ignored; 0 measured; 1 filtered out` (scancraft-driver lib, `discovery` skipped), `ok. 7 passed` (metrox lib), `ok. 3 passed` (conformance), `ok. 12 passed` (spec_camparam), `ok. 6 passed` (spec_device), `ok. 12 passed` (spec_frame), `ok. 12 passed` (spec_links), `ok. 11 passed` (spec_uvc); every suite `0 failed` |
| `metrox_probe --sim` | RESULT: PASS, 30/30 frames, 2.70 fps, clean stop |
| `metrox_probe --replay <capture>` | RESULT: PASS, 30/30 frames, pairs held back (400 ms gaps), clean stop |
| Conformance kit, simulator link | 11 passed, 0 failed, 0 skipped (no check skipped) |
| Conformance kit, replay link (synthetic 40-frame capture, `SCANCRAFT_METROX_DATA`) | 11 passed, 0 failed, 0 skipped; the recorded-capture stream test delivers 8 frames with 400 ms gaps and 3,839,936 points in the working range |
| Replay conformance run, point 7 before/after | 17.36 s without the `last_time_ms` reset (recording 5.26 s, disconnect_after_errors 5.04 s, pause_resume 4.05 s - each hitting the 5 s frame timeout) vs 4.44 s with it (0.87 / 0.05 / 1.25 s); the remaining time is the recorded 400 ms frame cadence itself |
| `cargo clippy -p scancraft-driver-metrox --all-targets --no-deps -- -D warnings` | clean |
| Miri (nightly 2026-12-20) on the pure parts | run 2: **lib 7/7** (1.5 s - including the two new stream-ownership tests of section 5, finding 2), **`spec_camparam` 12/12** (22 s), **`spec_uvc` 11/11** (3.4 s) and **`spec_frame` 9/9** of the tests run (29 min; the 3 skipped decode multi-megapixel frames - all six modes, mode 5, mode 3 stacked - and take tens of minutes each under interpretation, as run 1 found when it stopped on the mode-5 test after 35 min). No UB flagged in any completed test. The ownership scheme around the libusb FFI is now Miri-checked with fake transfers (section 5); the FFI calls themselves cannot run under Miri (section 4) |
| `packaging/cross/build_windows.sh` (Windows cross-build) | PASS in run 2 as well: `SCANCRAFT_ACCEPT_MSVC_LICENSE=1 SKIP_INSTALLER=1 OUT=/tmp/dist-windows TARGET_DIR=/tmp/win-target CACHE=/tmp/win-cache` - cargo build 84 s (warm cache; run 1 cold was 1270 s), zip 51 s, PE checks pass (static C runtime, icon, version resource, embedded commit `caba9ee`), exit 0. Prerequisites from run 1 still in the sandbox (clang/lld/llvm, cargo-about 0.6.6, cargo-deny 0.18.4, cargo-xwin 0.24.2 + MSVC CRT/SDK cache); `api.clearlydefined.io` is unreachable from the sandbox (cargo-about warns, non-fatal, same as run 1) |
| MetroX crate itself for Windows (not an app dependency yet, so the script does not reach it) | run 2: `cargo-xwin build --release --target x86_64-pc-windows-msvc -p scancraft-driver-metrox --all-targets` (same xwin flags/cache as the script): PASS in 14 s - lib, all 6 test binaries and `metrox_probe` compile and link, only benign LNK4099 "cannot find CRT PDB" linker notes. `src/usb.rs` is `#[cfg(target_os = "linux")]`, so the point 1/2/6 code is not part of the Windows build |

The replay capture used above is synthetic (generated with `SimLink::render` + a `cap.log` with
pair timing, outside the repo); no real recording was available. Every new regression test -
run 1's and run 2's (section 5) - was also run against the pre-fix code (the fixed file swapped
out via `git show HEAD:...`) and fails there; the fixed file was restored and re-verified after
each check.

### Clippy note

The brief's exact command, `cargo clippy -p scancraft-driver-metrox --all-targets -- -D
warnings` (without `--no-deps`), also lints the path dependency `scancraft-driver` and fails
there on 6 **pre-existing** `src/mock.rs` lints (`wrong_self_convention` x2,
`too_many_arguments`, `manual_is_multiple_of` x2, `chunks_exact_to_as_chunks`) that exist on
`dev` with this toolchain (rustc 1.99.1) and are untouched by this branch. They were left for
a dev-side cleanup rather than renaming shared methods inside a PR-fix branch; with
`--no-deps` the MetroX crate itself is clean.

## 4. What could not be checked without hardware

- **All libusb paths in `src/usb.rs`** (transfer submission, the isochronous ring, stall
  recovery, cancel waits, the unplug scenarios of points 1-2): no MetroX (and no USB device
  at all) in the sandbox. The ownership scheme around them is now Miri-checked with fake
  transfers (section 5, finding 2) and everything splittable out of the callbacks is
  unit-tested (`StreamState::finish_transfer` and friends); the FFI calls themselves
  (submit, cancel, `handle_events`) still need a run on the author's scanner.
- **Miri on the FFI parts**: Miri cannot execute the libusb calls, so those never run under
  it; everything around them that can be driven without libusb now is (section 3, section 5).
- **The Windows link**: the crate has no Windows USB link (the README says so); the
  cross-build only proves the crate compiles for `x86_64-pc-windows-msvc` without the Linux
  `rusb` dependency.
- Real-scanner behaviour of the new capability values (section 1): the mode text and ranges
  come from the contributor's protocol notes, not from a maintainer-run scanner.

## 5. Review of this branch (run 2, 2026-12-21)

An independent review of the run-1 commits (`origin/agent/metrox-pr1...d6073df`) returned 6
findings (0 high, 2 medium, 4 low). Each was checked against the code; **all six held and all
six are fixed** in run-2 commits `7532966`, `0907333`, `a569739`, `4c444e5` (plus the
comment-only `79c6145`), each with a regression test that was run against the pre-fix code
(the fixed file swapped out via `git show HEAD:...`) and fails there.

### Finding 1 (medium) - `user_data` derived from a Box reborrow: holds, fixed (`7532966`)

The review was right: `start_stream` took `user = &mut *stream as *mut Stream` before the loop
that pushes into `stream.buffers` / `stream.transfers`. Under Stacked Borrows those pushes
reborrow the Box and pop the earlier tag, and `Box::into_raw` yields a different one - the
callbacks then wrote through a stale `user_data`. The allocation is now built by
`alloc_stream`: the transfers are filled while the Box is owned normally, `Box::into_raw`
hands the allocation to the raw pointer, and every `user_data` is derived from that final raw
pointer and set afterwards.

Miri also caught a second aliasing bug in the same path that the review missed:
`iso_packet_desc` is a **zero-length array field**, so `(*t).iso_packet_desc.as_mut_ptr()` /
`.as_ptr()` is a zero-size retag whose tag covers no bytes - writing/reading the trailing
descriptors through it is UB under Stacked Borrows. Both sites (`alloc_stream`,
`transfer_done`) now use `addr_of_mut!` / `addr_of!`, which keep the transfer pointer's own
tag.

### Finding 2 (medium) - the ownership claim was reasoning only: holds, fixed (`7532966`)

`alloc_stream` takes the transfer allocator as a parameter, so the tests drive the real
ownership code with a fake `libusb_alloc_transfer` (a zeroed Rust allocation with room for
the iso descriptors) and hand-called callbacks: link-side raw-pointer writes interleaved with
callback writes through `user_data`
(`stream_ownership_holds_when_the_callback_writes_through_user_data`), and the payload path
delivering a whole frame through `user_data`
(`a_hand_called_callback_delivers_a_frame_through_user_data`). Both pass under Miri. Teeth
verified: with the old user-from-Box pattern restored, Miri aborts with "Undefined Behavior:
trying to retag from `<tag>` for Unique permission at `alloc...[0x0]`, but that tag does not
exist in the borrow stack" - exactly the review's scenario. What still cannot run under Miri:
the libusb calls themselves (submit, cancel, `handle_events`).

### Finding 3 (low) - Drop released the context with transfers in flight: holds, fixed (`7532966`)

`UsbLink`'s `ctx` / `handle` are `ManuallyDrop` now; `Drop` leaks both (and releases no
interface) when the link is `unusable` - a timed-out cancel leaves the leaked stream's
transfers possibly live inside libusb, and libusb_close / libusb_exit with transfers in
flight is undefined. The OS reclaims them at process exit. On the normal path the handle is
dropped before the context (libusb_close before libusb_exit).

### Finding 4 (low) - `set_parameter` error path left `settings_sent` stale: holds, fixed (`0907333`)

A failed `set_control` (the write may have partly happened - the device took the value and
the read-back failed) returned early without touching `settings_sent`, so the next
`start_scan` trusted the stale pair and sent nothing. The error path now clears
`settings_sent`, like the attach error path in `start_scan`. Test
`a_failed_set_parameter_clears_the_sent_settings` (exposure and gain) fails on the old code
with exactly that symptom (no writes on the next start).

### Finding 5 (low) - cap.log position matching (the rest of point 7): holds, fixed (`4c444e5`)

`parse_cap_log` now matches times to frame files **by frame number** (the completion lines
name it, the file names carry the same counter) instead of by position; a deleted frame file
or an extra log line no longer shifts every later frame's time. A frame with no log line
makes the timing unknown (the caller's even 200 ms spacing); a log without any frame number
keeps the old positional matching. Test
`cap_log_times_are_matched_by_frame_number_not_position` fails on the old code (frame 7 got
200 ms instead of 400 ms). This closes the last open part of review point 7.

### Finding 6 (low) - `redact_serial` gaps and the `Debug` derive: holds, fixed (`a569739`)

The deviceID emptying needed valid UTF-8 and a key at the line start; flow-style YAML
(`{deviceID: ...}`) or a non-UTF-8 file kept the value, and only the exact USB serial string
was zeroed there - a deviceID differing from it survived into the shared project copies. A
byte-scan catch-all now blanks every `deviceID` value in place (key positions only - line
start, `{` or `,` - so a `deviceID:` inside another key's quoted value is left alone); the
line pass is unchanged for well-formed files. `CamParam`'s derived `Debug` printed the real
`device_id`; it is a manual impl now that shows `<redacted>`. Tests: flow-style, non-UTF-8
and quoted-value redaction (the first two fail on the old code) and a Debug-output test.

### Review claims checked and not actioned

- The review's clippy note (6 lints in `scancraft-driver/src/mock.rs` without `--no-deps`):
  confirmed pre-existing on `dev` with this toolchain, outside this diff - unchanged from
  run 1 (section 3, clippy note).
- Capability fields honest (empty `color_off` / `laser_settings` / `laser_exposure_auto`,
  `LaserExposure` refused): re-checked, no change needed.
- The review found no high findings; nothing in its verification section contradicted run
  1's numbers.
