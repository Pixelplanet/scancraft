# Revopoint MetroX driver

MetroX protocol work contributed by Sirgio Labs from Sirgio Datum
(github.com/King1704G/sirgio-datum), under ScanCraft's MIT OR Apache-2.0. No Revopoint binaries,
firmware, DLLs or calibration files are included: the calibration is read from the scanner when it
connects. Protocol notes with evidence: [`docs/protocol/metrox.md`](../../docs/protocol/metrox.md);
bring-up status: [`docs/guides/bringup-metrox.md`](../../docs/guides/bringup-metrox.md).

The MetroX is a standard UVC device: on-device depth arrives as Y16 frames on a SuperSpeed
isochronous endpoint, and its calibration is readable through a read-only extension-unit file
channel. No vendor commands are sent.

## What works

| | Availability |
| --- | --- |
| Full-field HD (the MetroX's structured-light depth) | `Available` |
| Cross Lines, Parallel Lines | `NotImplemented`: switched by vendor register commands over the HID channel, which this driver does not send |
| Feature tracking | `Available` |
| Marker tracking | `NotImplemented`: the IR images (stream modes 2/3/5/6) have not been tried with the marker detector |
| Color tracking | `NotImplemented`: the colour camera is not read yet (so `has_rgb_camera: false`) |
| Objects | Normal (5007 us / gain 1, the power-on values) and Dark (15000 us / gain 8) |
| IMU | none |

- Stream mode 1 (dense 800x600 depth) for preview and scan; `MetroxOptions::mode` selects another
  of the six Y16 modes. Preview and scan share one stream (the scanner needs 7-9 s from start to
  its first frame); the preview image is the depth map in grey.
- Intrinsics: the rectified left camera `pL` from the scanner's `camparam.yaml`, scaled to the frame
  size; depth unit from the device (1/100 mm).
- The scanner sends every exposure as two frames ~40 ms apart: the driver sends the first of each
  pair (about 2.7 frames per second) and records both.
- `timestamp_ms` is host time when the frame completed: the MetroX sends no device clock.
- `set_parameter`: `DepthExposure` / `DepthGain` within the range the device reports, applied
  between frames, also while streaming. Everything else returns `InvalidParameter`. Exposure and
  gain persist in the scanner until power-off, so `disconnect` restores the values found at connect.
- Recording: every frame exactly as received, in `MTRX` records (format `metrox-y16-v1`, described
  in `recording_info` together with the calibration file).
- Working range for the app's presets: 180-400 mm (Sirgio Datum's scans: 200-330 mm).

## Layout

| File | |
| --- | --- |
| `src/driver.rs` | `MetroxDriver` (`id` = `metrox`): discovery and connect |
| `src/device.rs` | `MetroxDevice`: the `ScannerDevice` contract on top of any link |
| `src/link.rs` | `MetroxLink`, the transport seam: control (file read, depth unit, exposure / gain) and media (start, frames, stop) - the POP 4's `ControlTransport` / `MediaTransport` split folded into one trait, because control requests must go between frames on the same interface |
| `src/usb.rs` | `UsbLink` (Linux): libusb, isochronous ring, stall recovery |
| `src/replay.rs` | `ReplayLink`: plays a recorded capture with its timing |
| `src/sim.rs` | `SimLink`: a synthetic scanner for the conformance test |
| `src/frame.rs`, `src/uvc.rs`, `src/camparam.rs` | pure decoding: stream modes and frame header, UVC payloads / probe / descriptors, the calibration file |
| `examples/metrox_probe.rs` | the one-minute hardware check |

The device runs its link on one thread that interleaves commands with frames; a slow consumer only
loses frames, it never stalls the USB stream.

## USB library

- **rusb (libusb) on Linux.** The depth stream is a SuperSpeed isochronous endpoint. `rusb`'s safe
  API has no isochronous calls, so `src/usb.rs` fills libusb transfers through `rusb::ffi` (the
  same ring and stall workaround as Sirgio Datum's `metrox_cap.c`, which has driven this scanner
  through libusb since 2026-12-03).
- **No system libusb?** When pkg-config finds none, `libusb1-sys` (via `rusb`) builds its
  **bundled libusb statically** into the binary (observed on a machine without libusb-1.0:
  `cargo:rustc-link-lib=static=usb-vendored`, libusb 1.0.27). That bundled copy is **LGPL-2.1**,
  so a distributed binary that contains it statically must meet the LGPL's terms (e.g. relinkable
  object files); installing the system libusb and linking dynamically sidesteps the question.
- **nusb** (0.2.9, pure Rust) was the first choice but has no isochronous transfers: its endpoint
  types are Bulk and Interrupt only.
- **Raw usbfs** would re-implement what libusb already does.
- `rusb` is a Linux-only dependency (`[target.'cfg(target_os = "linux")'.dependencies]`), so Windows
  and macOS builds need no libusb. There the crate builds, `discover` returns nothing and `connect`
  over USB says that the link is missing.

## Linux setup

1. libusb: `sudo pacman -S libusb` / `sudo apt install libusb-1.0-0-dev` (to build) and pkg-config
   (without them the build still works - libusb1-sys falls back to its bundled static copy, see
   "USB library" above).
2. Access to the device without root, `/etc/udev/rules.d/60-metrox.rules`:

   ```text
   SUBSYSTEM=="usb", ATTRS{idVendor}=="2207", ATTRS{idProduct}=="110c", MODE="0660", TAG+="uaccess"
   ```

   then `sudo udevadm control --reload` and replug the scanner. (The POP 4 has the same VID/PID;
   the rule covers both.)
3. A USB 3 port, ideally one wired to the CPU. If the scanner was powered through a host reboot and
   sends nothing, replug it.

While connected, the driver detaches `uvcvideo` from interfaces 0 and 1; libusb gives them back
when the link closes.

## Windows

Not implemented and **not tested on Windows**: the author should verify this part. What is known
(`docs/protocol/metrox.md` section 11): Revo Metro installs no driver and talks to the scanner
through Media Foundation and `KsProperty`, the same way Revo Scan talks to the POP 4, so the
MetroX very likely runs on the inbox `usbvideo.sys`. A Windows link would implement `MetroxLink`
like `scancraft-driver-revopoint/src/usb/windows.rs` does for the POP 4:

- `IMFSourceReader` on the DepthCam function, Y16 media type of the wanted mode;
- `IKsControl::KsProperty` on extension unit 4 (GUID `c2211a6d-787e-3c4a-ac06-7e434b676f9a`) for
  the file channel (selectors 1/2) and the depth unit (selector 14);
- exposure and gain through the camera-terminal / processing-unit properties
  (`IAMCameraControl` / `IAMVideoProcAmp` or `KsProperty`).

Replacing the driver with WinUSB (Zadig) would let this crate's libusb code run, but `usbvideo`
would lose the interface and Revo Metro would no longer see the scanner. Not recommended.

## Tests

```bash
# spec tests, the simulator and the conformance kit (no scanner, no data):
cargo test --release -p scancraft-driver-metrox

# the same plus a real recording (both paths outside the repository):
SCANCRAFT_METROX_DATA=<capture folder> SCANCRAFT_METROX_CAMPARAM=<camparam.yaml> \
    cargo test --release -p scancraft-driver-metrox
```

A capture folder is what Sirgio Datum's `metrox_cap` writes: `in/f_800x600_NNN.y16` (one raw frame
per file, header included) and `cap.log` (`[seconds] frame N complete` lines). Without the
variables the recording tests print "skipped" and pass. Recordings and calibration files never go
into git.

The driver also accepts two virtual transports, for tests and offline work:
`DeviceTransport::Virtual { name: "metrox-sim" }` and `"metrox-replay:<capture folder>"`
(calibration from `$SCANCRAFT_METROX_CAMPARAM` or `<folder>/camparam.yaml`). `discover` never lists them.

## Hardware check

```bash
cargo run --release -p scancraft-driver-metrox --example metrox_probe
```

About a minute: finds the scanner, connects (reads the calibration over the extension unit),
streams 30 frames in mode 1, prints the intrinsics and per-frame depth statistics, stops cleanly
and ends with `RESULT: PASS` or `RESULT: FAIL (...)`. It prints no serial number.
`--sim` and `--replay <folder>` run it without hardware.

Safety, as for the POP 4 (`docs/HANDOFF.md` section 3): one client at a time (close Revo Metro and
Sirgio Datum), never kill it while it streams, replug the scanner if no frame arrives.

## Not done

- A run of this crate on a real MetroX (`metrox_probe`, then the conformance kit with
  `ConformanceOptions::gentle()`).
- The Windows link; the colour camera; laser-line modes; Marker tracking on the IR images.
- App: one line in `apps/scancraft/src/app.rs` (`registry.register(Arc::new(MetroxDriver::new())).await;`)
  and a decoder arm for `metrox-y16-v1` in `apps/scancraft/src/replay.rs` (`--replay-pass`).
