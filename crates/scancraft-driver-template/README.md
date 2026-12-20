# Template scanner driver

A small **fake** scanner that passes the conformance kit, meant to be copied and turned into a
real driver. Every function carries a comment saying what a real driver must do in its place.
Read [`docs/guides/adding-a-scanner.md`](../../docs/guides/adding-a-scanner.md) first; this file is
the short version.

## What the fake does

- `TemplateDriver` registers as `template`, discovers nothing (there is no hardware) and opens a
  `TemplateDevice` for any transport it is given.
- The device declares **Full-field HD + Feature tracking + Normal objects** available, Marker
  tracking as `NotImplemented`, and nothing else. Capabilities are the promise the app and the
  conformance kit hold the driver to.
- A stream sends a 160x120 depth map every 50 ms: a flat plane at 300 mm with a square raised to
  265 mm, plus an IR image and a device millisecond timestamp. Depth intrinsics come from
  `render_frame`.
- `set_recording` + `start_scan` write the frames it sends to `pass-<id>/raw.bin` in a small
  self-describing format (`TMPL`, `u32` length, payload) through `RawRecorder` (the file is the compressed chunked form: read it with
  `scancraft_driver::recording::open_file`), and
  `recording_info` describes the format, the calibration and the files for `capture.json`.
- `stop_scan` / `disconnect` end the stream task; the frame channel closes. Pause stops frames,
  resume continues them.

## Copy it

```bash
cp -r crates/scancraft-driver-template crates/scancraft-driver-acme
```

Then:

1. Rename the package to `scancraft-driver-acme` in `Cargo.toml`, add it to the `members` list in
   the workspace `Cargo.toml`, and add `scancraft-driver-acme = { path = "crates/scancraft-driver-acme" }`
   to `[workspace.dependencies]`.
2. Rename `TemplateDriver` / `TemplateDevice` and set `id()` / `name()` to the vendor.
3. Replace, in this order (the guide's phases):
   - `TemplateDevice::new`: device identity, resolution, working range, calibration, and the
     **honest** capabilities and mode lists;
   - `discover`: find the scanner (UDP/mDNS/USB/SDK) and return its transports;
   - `connect`: open the control channel and read device info;
   - `start_scan`: send the vendor's start sequence for the chosen mode, then decode frames in the
     streaming task; `render_frame` is the placeholder for the real decoder;
   - `start_preview` / `stop_preview`, `pause_scan` / `resume_scan`, `stop_scan`, `disconnect`;
   - `set_parameter`: send the parameter the vendor accepts, and return `InvalidParameter` for
     what it does not;
   - `set_recording` / `recording_info` / `encode_record`: keep what the device sent (the raw wire
     bytes are better than re-encoding a decoded frame) and describe how to decode it.
4. Keep `the_template_passes_the_conformance_kit` green and add the driver's own scene tests (a
   flat target's plane RMS, a known object's size).

## Run the kit

```bash
# the template's own test runs the kit against the fake template:
cargo test --release -p scancraft-driver-template

# the example runner checks the simulator (driver 'mock'), not the template:
cargo run --release -p scancraft-driver --example conformance
```

To run the kit against your driver from this crate, add a test like the template's:

```rust
let report = scancraft_driver::conformance::connect_and_run(
    &AcmeDriver,
    &acme_transport,
    &scancraft_driver::conformance::ConformanceOptions::default(),
).await;
assert!(report.is_ok(), "{report}");
```

On real hardware, start with `ConformanceOptions::gentle()` (one start and stop after frames; no
mode switching, no stop before the first frame, no disconnect while streaming), then the defaults
once the stop paths and the emitters are known (extra frames and timeouts are in
`ConformanceOptions`). See the guide's safety section.

## Plug it into the app

One line in `apps/scancraft/src/app.rs`, next to the existing registrations:

```rust
registry.register(Arc::new(RevopointDriver)).await;
registry.register(Arc::new(MockDriver)).await;
registry.register(Arc::new(AcmeDriver)).await;   // add the import too
```

Then the device appears under **Connect** as soon as `discover` returns it. Connecting by a typed
IP address is currently hard-wired to the Revopoint driver (`ScanCraftApp::connect_ip`); a driver
that only connects by IP needs a small app change, described in the guide.
