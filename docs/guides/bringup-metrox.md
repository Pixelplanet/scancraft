# Scanner bring-up checklist: Revopoint MetroX

The checklist from `scanner-bringup-checklist.md`, filled in for the MetroX driver
(`crates/scancraft-driver-metrox`). Phases 0-2 were done in Sirgio Datum (Linux, the owner's
MetroX); the evidence lives there and is condensed in `docs/protocol/metrox.md`. MetroX protocol
work contributed by Sirgio Labs from Sirgio Datum (github.com/King1704G/sirgio-datum).

**Scanner:** Revopoint MetroX (firmware string read at connect, printed by `metrox_probe`)
**Connection:** USB 3 (UVC Y16 on a SuperSpeed isochronous endpoint; libusb on Linux)
**Branch:** `agent/metrox-driver`
**Started / last updated:** 2026-12-15 / 2026-12-21

---

## Phase 0 — Inventory

- [x] Model, firmware, connection and discovery method written down (`docs/protocol/metrox.md` §1-2)
- [x] Vendor software, its logs and its export formats listed: Revo Metro 5.8.8 (Windows);
      not needed for the driver (no vendor commands are sent)
- [x] Official SDK / existing open-source driver checked: no official SDK for Linux; Jason8-'s
      Revopoint-MetroX-Linux-Utility (MIT) and Sirgio Datum's `metrox_cap.c` (MIT, this driver's source)
- [x] Live driver chosen: the scanner is a standard UVC device with on-device depth

## Phase 1 — Observe

- [x] Discovery → connect → stream → stop understood for the Y16 stream (standard UVC; no vendor
      start sequence) — `docs/protocol/metrox.md` §3
- [x] Control vs media: UVC controls + extension-unit file channel on interface 0, isochronous
      endpoint `0x82` on interface 1; no network, no TLS
- [x] Every claim tagged [C] / [I] in `docs/protocol/metrox.md`
- [x] No raw captures committed (recordings stay in the owner's data folder)

## Phase 2 — Talk (probe)

Done in Sirgio Datum with `metrox_cap` (2026-12-03..14) on the owner's MetroX:

- [x] Connects and reads identity + calibration (`camparam.yaml` over the file channel, byte-identical to an earlier copy)
- [x] Streams modes 1-6 and stops cleanly; first frame 7-9 s after start
- [x] Frames decoded into depth (1/100 mm, rectified left camera `pL`)
- [x] Flat-target / known-size check: 20 mm lithographic dot board, 346 frames, ~5,500 neighbour
      pairs: spacing error +731 ppm (+0.07 %), no shear with `pL` (camera-model notes, §7 of the protocol doc)
- [ ] The same from this crate's code: `metrox_probe` on the real scanner (pending; see Phase 4)

## Phase 3 — Driver crate

- [x] Crate `crates/scancraft-driver-metrox` created from the template's structure, registered in the workspace
- [x] `discover` (Linux USB; a POP 4 with the same VID/PID is told apart by its Y16 sizes) + `connect`
      (USB, `metrox-sim`, `metrox-replay:<folder>`)
- [x] `DeviceInfo` and capabilities honest: Full-field HD + Feature + Normal/Dark available; laser
      lines, Marker and Color `NotImplemented` with reasons; no IMU; colour camera not read (`has_rgb_camera: false`)
- [x] Preview, scan, stop, disconnect; preview and scan share one stream
- [x] `frame_index` / `timestamp_ms` strictly increasing (host clock: the MetroX sends no device time)
- [x] Pause / resume
- [x] `set_parameter`: depth exposure / gain within the device-reported range; everything else `InvalidParameter`
- [x] Recording: every frame as sent (`MTRX` records), `recording_info` with the calibration file
- [x] Driver tests green: `cargo test --release -p scancraft-driver-metrox` (re-run on `dev` by the
      maintainers after the review fixes; see `docs/reports/2026-12-20-metrox-pr-fixes.md`)

## Phase 4 — Conformance and replay

- [x] `cargo test --release -p scancraft-driver-template` green (kit unchanged)
- [x] Kit passes on the simulator (`metrox-sim`): 11 passed, 0 failed, 0 skipped
- [x] Kit passes on a real recording played back with its timing (`SCANCRAFT_METROX_DATA`; the
      recording stays outside git, maintainers re-ran the kit on a synthetic capture - see
      `docs/reports/2026-12-20-metrox-pr-fixes.md`)
- [ ] Kit on the real device — not run with this crate's code: the author's MetroX runs Sirgio
      Datum (phases 0-2 above), and the maintainers have no MetroX. Suggested first run:
      `metrox_probe` (one start, frames, one clean stop), then `ConformanceOptions::gentle()`
      (its frame timeout is raised for the scanner's 7-9 s first frame)
- [ ] `scancraft --replay-pass` needs a decoder arm for `metrox-y16-v1` in `apps/scancraft/src/replay.rs` (not written)

## Phase 5 — App

- [ ] Register `MetroxDriver` in `apps/scancraft/src/app.rs` (one line + `use`; left to the maintainer)
- [ ] Static and handheld scans in the app — not done

## Phase 6 — Contribute

- [x] Driver tests and the conformance test are in the branch
- [x] Crate README + `docs/protocol/metrox.md`
- [x] No serial numbers, user names, calibration files or proprietary binaries in commits
- [ ] Workspace tests — not run here (only the touched crates; the app's GPU stack was not built)

## Safety sign-off

- [x] One client at a time: the probe and the README say to close Revo Metro and Sirgio Datum
- [x] Streams end through stop / disconnect (cancel transfers, alt setting 0); `Drop` is best effort only
- [x] No vendor register writes, no firmware access, no HID writes; extension-unit SETs are limited to
      the file channel's open/close and the depth-unit query id
- [x] Exposure / gain changes are restored at disconnect (they persist in the scanner until power-off)
- [ ] Recovery tested with this crate (replug) — pending a hardware run of this crate
