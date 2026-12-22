# Adding a scanner to ScanCraft

A practical manual for you and your AI coding agent. It takes a scanner that ScanCraft does not
support yet and works towards one of two outcomes:

- **Level 0 (no driver):** your scanning software exports point clouds or meshes and Import Scan
  brings them into ScanCraft's Clean, Align and Mesh stages. Many users stop here and it is the
  right answer whenever the vendor export is good enough.
- **A live driver:** ScanCraft talks to the scanner itself — preview, scan, stop — and the app's
  tracker, fusion and meshing work exactly as they do for the Revopoint POP 4.

ScanCraft's first driver was built this way: from our own interoperability analysis of a scanner
we own, with no vendor SDK and no protocol documentation. Its history is the worked example
throughout this guide (`AGENTS.md`, `docs/protocol/`, `docs/architecture/scan-modes.md`,
`docs/architecture/usb-transport.md`). Everything here is about *your* scanner and *your* copy of
ScanCraft; no vendor facts are assumed.

The companion checklist (`scanner-bringup-checklist.md`) is the same phases with exit criteria and
room for evidence. Keep it up to date; it is how you report progress to yourself and to the
people reviewing the driver.

---

## 1. Before you start

- **Work on a branch.** In a clone: `git switch -c agent/<scanner>-driver`. In the original
  development setup several agents share one checkout and each works in its own worktree
  (`AGENTS.md`, working rules).
- **Build and test what you touch while iterating**, and run the workspace tests once at the end:

  ```bash
  cargo test --release -p scancraft-driver -p scancraft-driver-template
  cargo test --release --workspace -j$(nproc)          # Linux/macOS
  # Windows PowerShell: cargo test --release --workspace
  ```

- **Keep a data folder outside the repository** for recordings, captures and scratch builds. A
  raw stream is megabytes per second; test data never goes into git. The repository refuses very
  large files on purpose.
- **Read first:** `AGENTS.md` (working rules), `docs/HANDOFF.md` §1 (where the project stands) and
  §3 (scanner safety rules), `docs/architecture/scan-sessions.md` (projects, passes, frames), and
  the driver reference in this guide's section 3.

You need: the scanner, the vendor software that drives it, permission to analyse both, and a
computer where you can capture traffic or USB without disturbing other work.

---

## 2. Level 0 — no driver: import the vendor's exports

ScanCraft can already use scans produced by the vendor software. **Import Scan** accepts:

| Format | Notes |
| --- | --- |
| PLY | binary or ASCII; `x y z` and optional `nx ny nz`; vertex colours optional |
| OBJ | vertices and faces; point clouds as vertex-only files |
| STL | triangles; normals are derived from the faces |
| SFSCAN | recording of the Steam Frame scanner app (headset poses, depth and colour frames); fused into a surface on import (`crates/scancraft-headset`) |

What the app does with an imported file (`apps/scancraft/src/imports.rs`, `scancraft_io::import_scan`):

1. Reads the points and keeps normals from the file; without normals it takes them from the mesh
   faces, else estimates them from the neighbourhood. Normals drive meshing, so a file with
   correct per-point normals is the best export.
2. Treats units as **millimetres**. If the whole cloud is smaller than 2 units across it warns
   that the file is probably in metres (it does not move the points).
3. Runs the object isolation on the imported cloud as it would for a captured pass, so floor and
   clutter can be removed with the Clean tools.
4. Reads `marker_framework.mkf` from the same folder, if present, as the pass's marker map
   (Revopoint's format; only useful if the export came with it). A broken marker file only warns.
5. Makes the file one *pass*. Several exported files become several passes you can align: Align
   All for a moving scanner, Align Pass for a turntable scan, or Point Pairs / datums for
   scans without overlap.

Recordings of the headset app and its exported surfaces (a PLY whose header says
`comment steamframe-scanner`) become **rough passes**: millimetres off, a point every few mm. On
the Align stage, **Detail Areas** paints the places on them that need a detail scan (areas painted in the headset
come along) and
**Align Here** places a detail pass at its mark. Merge uses a rough pass only where no other pass
has the surface. Measurements and limits: `docs/reports/2026-12-22-headset-import.md`.

How to find the export that works best:

- **Point cloud vs mesh.** A raw point cloud from the vendor is usually best for Clean and Mesh.
  A mesh is fine for measuring and aligning, but it has already been smoothed and decimated; don't
  use it to judge ScanCraft's mesher.
- **Normals.** Prefer an export that writes normals (PLY with `nx ny nz`). If it doesn't, check how
  the estimate looks: sharp edges stay sharper when the file has real normals.
- **Per-pass files.** If the vendor software can export each scan separately instead of one fused
  cloud, do that: ScanCraft aligns passes itself and keeps the reference/alignment UI meaningful.
- **Density.** A scan at the vendor's normal density (0.2–1 mm point spacing) is right. Decimated
  0.5–1 mm meshes are fine for alignment; very coarse preview clouds lose the shape details the
  mesher needs.
- **Units.** Check one known dimension (a ruler on the object) in ScanCraft's measuring tool. If
  everything is 1000x too small, the file is in metres; re-export in mm or scale with Scale from
  Lengths.

The real-scan test set used by the repository (`testdata/README.md`) is exactly this: three Revo
Scan exports of one part (`raw_preview.ply`, Revo's `marker_framework.mkf`, Revo's fused clouds),
published as a GitHub release asset and fetched with `tools/testdata/fetch.sh`. It shows the level
of detail ScanCraft expects from an export.

**Stop here if:** you only need to align, clean, mesh or measure existing scans, and you can get
per-pass point clouds with normals out of the vendor software. There is no driver to write.

---

## 3. What ScanCraft needs from a live driver

A driver is a Rust crate that implements two async traits in `scancraft-driver` and returns
`scancraft_core` frame types. The app, the pipeline and the tracker are transport-agnostic: they
never see HTTP, USB or a vendor SDK, only these types.

Read these files before writing code — they are short and are the real specification:

- `crates/scancraft-driver/src/traits.rs` — `ScannerDriver`, `ScannerDevice`
- `crates/scancraft-driver/src/types.rs` — `DeviceInfo`, `ScannerCapabilities`, `ScanConfig`, `DeviceParam`, `DriverError`
- `crates/scancraft-driver/src/modes.rs` — the scan / tracking / object vocabulary
- `crates/scancraft-core/src/frame.rs` — `DepthMap`, `PinholeIntrinsics`, `SensorFrame`, `PreviewFrame`, colour, IR, stereo
- `crates/scancraft-core/src/imu.rs` — `ImuSample`
- `crates/scancraft-driver/src/recording/mod.rs` — `RecordingTarget`, `RawRecorder`, `RecordingInfo`
- `crates/scancraft-pipeline/src/lib.rs` — `pipeline_for`, `DepthSource`, `PassPipeline`
- `crates/scancraft-slam/src/` — the tracker that consumes the points

### 3.1 The two traits

```rust
#[async_trait]
pub trait ScannerDriver: Send + Sync {
    fn id(&self) -> &'static str;          // stable id, e.g. "acme"
    fn name(&self) -> &'static str;        // display name
    async fn discover(&self) -> Result<Vec<DiscoveredDevice>, DriverError>;
    async fn connect(&self, transport: &DeviceTransport) -> Result<Box<dyn ScannerDevice>, DriverError>;
}

#[async_trait]
pub trait ScannerDevice: Send + Sync {
    fn info(&self) -> &DeviceInfo;
    fn capabilities(&self) -> &ScannerCapabilities;
    async fn start_preview(&mut self) -> Result<mpsc::Receiver<PreviewFrame>, DriverError>;
    async fn stop_preview(&mut self) -> Result<(), DriverError>;
    async fn start_scan(&mut self, config: &ScanConfig) -> Result<mpsc::Receiver<SensorFrame>, DriverError>;
    async fn pause_scan(&mut self) -> Result<(), DriverError>;
    async fn resume_scan(&mut self) -> Result<(), DriverError>;
    async fn stop_scan(&mut self) -> Result<(), DriverError>;
    fn imu_stream(&mut self) -> Option<broadcast::Receiver<ImuSample>>;
    async fn set_parameter(&mut self, param: DeviceParam) -> Result<(), DriverError>;
    async fn disconnect(&mut self) -> Result<(), DriverError>;
    fn set_recording(&mut self, target: Option<RecordingTarget>) -> bool { false }
    fn recording_info(&self, config: &ScanConfig) -> Option<RecordingInfo> { None }
}
```

`discover` returns one `DiscoveredDevice` per scanner: driver id, model, serial, the transports it
offers and the one to use by default (`DeviceTransport::WiFi { ip, control_port, data_port,
imu_port }`, `Usb { vid, pid, serial, control_interface, stream_endpoint }` or `Virtual { name }`).
`connect` opens the chosen transport.

### 3.2 `DeviceInfo` — what the Connect card shows

```rust
pub struct DeviceInfo {
    pub vendor: String,
    pub model: String,
    pub serial_number: String,       // never a real serial in commits (see section 6)
    pub firmware_version: String,
    pub active_transport: DeviceTransport,
    pub depth_resolution: (u32, u32),  // must match the depth frames you send
    pub rgb_resolution: Option<(u32, u32)>,
    pub recommended_distance_range_mm: (f32, f32), // the working range the app presets use
    pub imu_to_sensor: Option<[f32; 4]>, // IMU axes -> scanner axes, unit quaternion
}
```

The conformance kit checks that the fields are non-empty and consistent with the frames and
capabilities. `depth_resolution` is the scan resolution, not necessarily the preview resolution.

### 3.3 `ScannerCapabilities` and the mode vocabulary

```rust
pub struct ScannerCapabilities {
    pub has_rgb_camera: bool,
    pub has_imu: bool,
    pub has_hardware_turntable_control: bool,
    pub supported_laser_modes: Vec<String>,
    pub supports_single_shot: bool,
    pub supports_continuous_scan: bool,
    pub supports_marker_tracking: bool,
    pub supports_feature_tracking: bool,
    pub supported_transports: Vec<String>, // "WiFi", "USB", "Virtual", ...
    pub modes: ModeSupport,
    pub manual_exposure: bool,             // do DepthExposure / DepthGain change the images?
    pub color_off: Vec<(LightSource, TrackingMode, String)>, // modes that stream no colour, and why
}
```

`color_off` lists the light × tracking pairs whose scan sends no colour frames on the current
link even with `color_texture` (the POP 4 over USB with Cross Lines or Single Line, unless
Color tracking), with the reason the app shows. The app reads it before Start (`scan_color_refusal`): with the
live AI mask on, such a pass is captured unmasked instead of waiting for a colour view. Keep it
in step with what `start_scan` really streams; a missing entry makes a masked pass hold its first
frames for about 6 s before it goes on unmasked. The conformance kit does not check it yet.

`ModeSupport` maps the vendor's modes onto ScanCraft's vocabulary (Revo's values are the
discriminants, but any vendor can use them):

- `LightSource`: `FullFieldHd`, `SingleLine`, `CrossLines`, `ParallelLines`, `VcselRapid`,
  `Turntable`, `HybridHd` — what lights the scene and where depth comes from.
- `TrackingMode`: `Feature`, `Marker`, `GlobalMarker`, `Color` — how frames are aligned. This is
  **host-side** in ScanCraft; a driver only has to supply the frames the mode reads.
- `ObjectType`: `General`, `Dark`, `Reflective`, `Face`, `Head`, `Body`, `BodyLarge`, `Large`,
  `Outdoor` — material / subject presets (exposure, gain, filtering).

Each entry carries an `Availability`:

- `Available` — this build can scan it; `start_scan` must succeed.
- `NotImplemented(reason)` — the hardware has it but ScanCraft's pipeline does not implement it
  yet; `start_scan` must return an error (and the app shows the reason).
- absent — the hardware does not have it (hidden in the UI).

`combinations` lists valid `(light, tracking, object)` triples; leave it empty when every
combination of the listed available modes is valid.

**Texts for the Scan Setup dialog (optional).** `ModeSupport::info` is a `ModeInfo`: per light
source, tracking mode and object preset a `ModeText` (a title the dialog shows, what it is for,
what it needs, when to avoid it, speed and detail levels 0-5, the working distance in mm, a
one-line status, the source document, and an optional badge such as "Handheld untested"), plus an
optional `RecommendedSetup` the dialog offers as a start. Leave it `ModeInfo::default()` and the
dialog builds from `ModeSupport` alone, with the library's generic names; a driver that fills it
gets the tiles' texts and tooltips. Rules: name only options the table offers (the conformance kit
checks it, and that a recommended start is startable), keep vendor wire words out of user texts, give
no speed or accuracy number you did not measure (the POP 4 laser modes print none), and derive
"needs" from `combinations` rather than writing it twice. The POP 4's texts are
`crates/scancraft-driver-revopoint/src/mode_texts.rs` (`describe`).

**Honesty rule:** never declare `Available` for something that does not work, never fake data, and
return `DriverError::InvalidParameter` for a `set_parameter` the device cannot honour. The
conformance kit checks all three, and the app shows a broken promise to the user.

### 3.4 `ScanConfig` — what the app asks for

```rust
pub struct ScanConfig {
    pub light: LightSource,
    pub tracking: TrackingMode,
    pub object: ObjectType,
    pub turntable_mode: TurntableMode,   // HandheldFreeform, TurntableContinuous, TurntableStep
    pub accuracy: AccuracyPreset,        // point pitch the fusion targets
    pub color_texture: bool,             // also send RGB while scanning
    pub fps: u32,
    pub laser_power: u8,                 // 1..=10
    pub depth_exposure_us: u32,
    pub depth_gain: u8,
    pub rgb_exposure_us: Option<u32>,
    pub rgb_gain: Option<u8>,
    pub camera_override: bool,           // user changed exposure/gain from the preset
}
```

`start_scan` should send the vendor's start sequence for this mode and preset. If the device
computes depth on board, use `depth_exposure_us` / `depth_gain`; if the device exposes
automatically, say `manual_exposure: false` and ignore them (the POP 4 in Full-field HD is such a
case).

### 3.5 The frames

**`SensorFrame`** is everything the scanner delivers for one capture instant:

```rust
pub struct SensorFrame {
    pub frame_index: u64,       // strictly increasing
    pub timestamp_ms: u64,      // the device's own monotonic millisecond clock
    pub depth: Option<DepthMap>,
    pub ir: Option<IrImages>,   // left (+ optional right) IR, rectified or not
    pub color: Option<ColorFrame>,
    pub imu: Option<ImuSample>,
    pub fringes: Option<FringeImages>, // phase-shifted patterns, if your device sends them
    pub dots: Option<IrImages>,        // second IR pair for laser+dots modes
}
```

Only the parts your mode produces need to be present. A Full-field-style mode fills `depth`
(and usually `ir`); a stereo mode fills `ir` and leaves depth to the host; colour recording adds
`color`; laser modes fill `ir` (and possibly `dots`).

**`DepthMap`** is the important one:

```rust
pub struct DepthMap {
    pub width: u32,
    pub height: u32,
    pub scale_mm: f32,             // raw u16 * scale_mm = millimetres
    pub data: Vec<u16>,            // row-major, 0 = no measurement
    pub intrinsics: Option<PinholeIntrinsics>, // fx, fy, cx, cy at this resolution
}
```

- Back-projection (`DepthMap::to_point_cloud`) maps a pixel to `x = (u - cx) * z / fx`,
  `y = z`, `z_up = -(v - cy) * z / fy`: +X right, +Y away from the scanner, +Z up, millimetres.
  That frame is what the tracker expects.
- The intrinsics must belong to **this depth image**. If the device delivers raw (distorted)
  images, either rectify them before building the `DepthMap` or supply the rectified camera model
  the app can use; a mismatch shows up as a warped cloud and tracking that slides.
- `0` means "no measurement" and is skipped. Fill unmeasured pixels with 0, not with a guess.
- `width * height` must equal `data.len()`, and it must equal `DeviceInfo::depth_resolution`.

**`PreviewFrame`** is for aiming: `frame_index`, `timestamp_ms`, `ir_image: Option<RgbImage>`,
`rgb_image: Option<RgbImage>`, `average_distance_mm: Option<f32>`, `imu: Option<ImuSample>`.
Images are `RgbImage { width, height, channels: 1|3|4, data }` (grayscale IR is `channels: 1`).

**Colour** (`ColorFrame`) carries the image, the compressed JPEG if the device sends one, a
timestamp on the **same device clock** as `SensorFrame::timestamp_ms` (the app pairs colour to
depth by it), and optionally the `ColorCamera` calibration (intrinsics at the image resolution and
the extrinsic from the depth frame). Without calibration the colour is only displayed/textured,
not projected into 3D.

**IMU** (`ImuSample`): orientation quaternion, angular velocity, linear acceleration and Euler
angles, each with a device timestamp. If the IMU's axes are not the scanner's, set
`DeviceInfo::imu_to_sensor` (a unit quaternion from IMU body axes to +X right / +Y forward /
+Z up); tracking uses it as a motion prior. If you cannot determine the mounting, leave it `None`:
tracking then relies on geometry only. The POP 4 mounting was measured from data
(`examples/imu_extrinsic_search.rs`); that method generalises.

### 3.6 Required for a first working scan vs optional

| Feature | Required? | Why |
| --- | --- | --- |
| `discover` + `connect` | yes | the Connect stage |
| `info` + `capabilities` | yes, consistent | UI and mode selection |
| `start_scan` with **one** mode that produces depth or IR | yes | the first scan |
| `stop_scan` + `disconnect` | yes | safety; a stream left running can hang the device |
| `start_preview` / `stop_preview` | strongly recommended | aiming, the Scan stage keeps it running |
| `pause_scan` / `resume_scan` | yes | the app's Pause button; no-ops are acceptable only if frames really stop |
| `set_parameter` | yes | exposure/gain controls; unsupported ones must error |
| `timestamp_ms` monotonic | yes | colour pairing, replay, tracking log |
| IMU | optional | motion prior; geometry tracking works without it |
| colour camera | optional | texture and Color tracking |
| markers | optional | marker tracking is host-side; the driver just sends the IR frames |
| laser / hybrid modes | optional | add after the first mode works |
| turntable control | optional | a manual turntable works through turntable capture |
| recording / replay | optional but expected for a real driver | §3.8, phase 3 item 8 |

### 3.7 What the pipeline does with the frames

`scancraft_pipeline::pipeline_for(&config, min_mm, max_mm)` picks a depth source from
`config.light`:

| `LightSource` | Depth source | What the driver must send |
| --- | --- | --- |
| `FullFieldHd` | on-device depth (`OnDeviceDepth`) | `depth` with intrinsics |
| `VcselRapid` | host stereo (`StereoMatchDepth`) | rectified `ir.left` + `ir.right` + `StereoRig` |
| `HybridHd` | host stereo (`HybridStereoDepth`) | IR pair / fringes as your device delivers them |
| `CrossLines`, `SingleLine` | host laser triangulation (`LaserLines`) | `ir.left` with the laser visible (and `dots` if the device alternates) |
| `ParallelLines`, `Turntable` | not implemented yet | — |

The same function picks a pose estimator from `config.tracking` (markers, colour features) or
uses the geometric tracker directly for `Feature`. Then `scancraft-slam`'s `Tracker` registers the
point cloud against the growing voxel model, keyframes, fuses and detects loss. **The driver does
no tracking**; it must only deliver correctly calibrated, time-stamped frames, one at a time, at a
steady rate. The app always works on the newest frame if the consumer falls behind, so short
bursts are tolerable, but a stream that delivers in large irregular batches makes tracking worse.

If you implement only `FullFieldHd` + `Feature` + `General` first, you get the whole app: preview,
scan, tracking, fusion, Clean, Align, Mesh, Export, and later colour. Add the other modes after
that works.

### 3.8 Recording and replay

A real driver should record what it receives so a pass can be decoded and processed again offline
(`--replay-pass`). The contract is in `crates/scancraft-driver/src/recording/mod.rs`:

- `set_recording(Some(target))` is called before `start_scan`; the target names `pass-<id>/raw.bin`
  and `raw_rgb.bin` (or the tool's `SCANCRAFT_RECORD_DIR` files). Return `false` only if the
  device has no stream to record.
- In `start_scan`, open a `RawRecorder` for the target and `push` each record. It writes on a
  background thread and drops records when the disk cannot keep up; it never slows the stream.
  Push the **bytes the device sent** if you can; re-encoding a decoded frame is second best.
  The recorder compresses each record (zstd, only when it shrinks) into a chunked file, so
  **read your recording back through `scancraft_driver::recording::container::RecordReader`** (or
  `recording::{open_span, open_file, read_file}`), never as raw file bytes; it also reads files
  written before the compression. A record is one `push`: keep it a unit your decoder can parse
  from the plain stream. `scan-sessions.md` §8 has the format.
- `recording_info(config)` describes the stream layout, the setup commands and the calibration
  files, and lists the files written. The app saves it as `capture.json` beside the recording.
- Replaying a pass needs a decoder for your `stream.format` in
  `apps/scancraft/src/replay.rs` (the `match format.as_str()` around line 373 has arms for the
  simulator and the POP 4). Until that exists, the raw files are still complete and can be decoded
  by your own tool.

The template driver writes a small self-describing format and returns a `recording_info` for it;
use it as the shape of your own.

### 3.9 Where the app uses the driver

- Registration: `apps/scancraft/src/app.rs` (`ScanCraftApp::new`, next to
  `registry.register(Arc::new(RevopointDriver)).await;` and the mock). Add one line for your
  driver and its `use`.
- Discovery: the Connect card asks every registered driver's `discover`; choosing a device calls
  `DriverRegistry::connect` with the transport from `DiscoveredDevice::selected_transport`. No app
  change is needed for that path.
- Typed IP connect: `ScanCraftApp::connect_ip` is hard-wired to the Revopoint driver and its
  ports. A driver that only connects by IP needs a second entry point or a transport parser in the
  app — document it rather than hacking the Revopoint path.
- The Scan stage: `begin_capture` calls `set_recording`, `start_scan`, `stop_scan`; `worker.rs`
  runs the frames through `pipeline_for`; Pause calls `pause_scan` / `resume_scan`.
- Mode UI: `apps/scancraft/src/scan_modes.rs` builds the dropdowns from `ModeSupport`; `mode_blocked`
  refuses to start a combination that is not `can_scan`.

---

## 4. Phases with exit criteria

The same phases are in `scanner-bringup-checklist.md`; fill that in as you go. Do them in order.
Phase 2 is where most projects fail or succeed.

### Phase 0 — Inventory

Collect, in writing:

- Exact model, firmware/software version, and what the vendor app is called and does.
- Connection: USB (UVC camera? HID? bulk? vendor SDK?), Wi-Fi / Ethernet (HTTP, RTSP, custom
  TCP/UDP, ports), Bluetooth; how the scanner is discovered.
- OS drivers and any installed vendor service/RPC that talks to the device.
- Vendor software logs and their locations; export formats the app offers.
- An official SDK, a published open-source driver, or community reverse engineering. **Prefer an
  official SDK or an existing open-source driver** if the licence allows it (`README`, `LICENSE`).
  Check that the licence permits your use and redistribution.
- What the device's own manual says about resolutions, range, frame rate and modes.

**Exit:** a short note in your branch (not necessarily upstream) listing all of the above, with
links and licence findings. Decide Level 0 vs live driver.

### Phase 1 — Observe

Capture the vendor software doing, in this order: **discovery → connect → preview → start scan →
a few seconds of stream → stop**. Then repeat with each mode you plan to support.

- Wi-Fi/Ethernet: Wireshark on the interface, filtered to the scanner's address. Note which port
  is control and which is media, and whether the traffic is plaintext or TLS.
- USB: USBPcap + Wireshark (Windows), or `usbmon` (Linux). Capture device enumeration first, then
  idle, then a scan.
- Static analysis only where needed: strings, then a disassembler (`3DCamera.dll`-style vendor
  libraries are the usual home of the protocol). Cite file offsets and function addresses.
- Read the vendor app's own logs, if it keeps them; they often name the commands it sends.

Rules for the evidence:

- Record, for every claim, **where it came from** (capture file + frame number, file offset +
  bytes, log line) and whether it is confirmed `[C]` or inferred `[I]`.
- Write notes as a new file under `docs/protocol/captures/` (do not edit existing notes). Use the
  existing ones as a template: title with date, source (capture file, vendor log, versions), user
  actions in order, then sections per topic with `[C]`/`[I]` tags.
- Do not commit raw captures: they contain serial numbers, Wi-Fi configuration, user names and the
  vendor's proprietary data. Keep them outside the repo and write sanitized notes.

**Exit:** you can explain discovery, connection, the start and stop sequence of one mode, and the
stream's framing well enough to write a probe. Every claim has evidence or is marked `[I]`.

### Phase 2 — Talk (minimal probe)

Write a small example program in your driver crate, like
`crates/scancraft-driver-revopoint/examples/usb_probe.rs` and `mode_check.rs`. It must:

1. Discover or connect to the scanner by the transport you found.
2. Read device identity and calibration; print them.
3. Start **one** stream using the exact start sequence from phase 1.
4. Decode one frame and check its geometry:
   - point a flat target (a board) at the scanner and compute the plane RMS;
   - scan a known object (a box, a calibration artefact) and compare a measured dimension
     against a ruler/caliper;
   - plot or print the depth image and the back-projected cloud.
5. Stop the stream cleanly, switch emitters off, disconnect.

Numerical exit criteria (adapt to the device, and record the numbers):

- A flat target at the middle of the working range: plane RMS ≤ the sensor's own noise level
  (the POP 4 achieves 0.2–0.26 mm; a good structured-light scanner is in the same order).
- A known dimension: within roughly 1 % of the true value, with no scale factor left unexplained.
- The frame rate and resolution match what the device promises.
- Repeat the run twice: same result, and the device is usable afterwards (no hung stream).

Do not move on until a static scene gives stable, correctly scaled geometry. Everything later
(tracking, alignment, meshing) is built on this.

### Phase 3 — Driver crate

Copy `crates/scancraft-driver-template` to `crates/scancraft-driver-<vendor>` (the template's
README has the exact steps), or start from `crates/scancraft-driver-revopoint` once your first
mode works. Then, incrementally:

1. `discover` — return real devices and transports.
2. `connect` / `TemplateDevice::new` — real identity, resolution, working range, calibration, and
   honest capabilities + mode table.
3. `start_scan` for your first mode: send the vendor setup, decode frames into `DepthMap` (+ IR,
   colour), keep `frame_index` and `timestamp_ms` monotonic, send at a steady rate.
4. `stop_scan` / `disconnect` — always send the vendor's stop and close the stream.
5. `start_preview` / `stop_preview` — if the device has a preview mode; otherwise a low-resolution
   copy of the scan stream is acceptable if it does not disturb scanning.
6. `pause_scan` / `resume_scan` — stop frames reaching the app (the device may keep streaming;
   drop or buffer and discard).
7. `set_parameter` — send exposure/gain/etc., and return `InvalidParameter` for what the device
   cannot do.
8. Recording (`set_recording` + `recording_info`), pushing the raw bytes.

Add your own tests as you go: decode a recorded frame (`include_bytes!` of a small fixture is fine
if it contains no personal data, otherwise generate it in the test), check the plane RMS, check
that a stop closes the receiver.

**Exit:** the conformance kit passes (phase 4), the probe's plane RMS and known-size checks pass
from the driver code (not just the probe), and `cargo test --release -p scancraft-driver-<vendor>`
is green.

### Phase 4 — Conformance kit and offline replay

The kit is `scancraft_driver::conformance`. It connects through your `ScannerDriver` and checks the
contract over the trait only (no HTTP/USB knowledge):

```bash
# the simulator, as a smoke test of the kit itself:
cargo run --release -p scancraft-driver --example conformance -- --driver mock

# your driver: add a test in your crate, like the template's
cargo test --release -p scancraft-driver-<vendor>
```

What it checks, and what a failure means:

| Check | Fails when |
| --- | --- |
| `connect` | connect errors or hangs |
| `device_info` | empty identity, zero resolution, nonsense working range, non-unit IMU quaternion |
| `capabilities` | transports missing/contradictory, RGB/IMU flags inconsistent, duplicate or dangling modes, no usable mode |
| `declared_modes` | an `Available` mode fails to start; a `NotImplemented` mode starts; a start hangs |
| `preview_start_stop` | preview fails, malformed images, non-monotonic preview timestamps, stop leaves it sending |
| `scan_stream` | no frames or not enough within the timeout, closed stream, non-monotonic timestamps/frame index, empty frames, wrong sizes, missing/invalid intrinsics, wrong resolution, depth outside the declared working range (units/scale), stop leaves it sending |
| `pause_resume` | pause returns an error or keeps sending; resume returns no frame; not idempotent |
| `stop_during_start` | stop before the first frame errors or leaves the stream open |
| `set_parameter_unsupported` | an unsupported parameter is accepted instead of rejected |
| `recording` | nothing written, empty files, missing `recording_info` / `stream` / `files` |
| `disconnect_after_errors` | disconnect errors/hangs, or a live stream survives it; not idempotent |

Options let you shorten timeouts and turn checks off while iterating (`ConformanceOptions`), and
`check_declared_modes` should stay off on real hardware until you know what the emitters do. The
kit always closes the streams it opens, including after a failure.

`--gentle` is the first run on a device whose stop paths are not proven yet: `scan_stream` starts
one scan and stops it after frames, and no other check starts a scan — the emitter check, pause,
recording, `stop_during_start` (stop before the first frame) and `disconnect_after_errors`
(disconnect while a scan is live) are reported as skipped (`preview_start_stop` still runs and
stops the preview after frames). `--skip-check <name>` leaves out single checks by name (`connect`
cannot be skipped); both are safer than editing the defaults.

For real hardware, run the example against it after adding your driver to
`crates/scancraft-driver/Cargo.toml` `[dev-dependencies]` and to
`crates/scancraft-driver/examples/conformance.rs`, then:

```bash
cargo run --release -p scancraft-driver --example conformance -- \
    --driver acme --transport wifi:192.168.1.50 \
    --ports <control,data,imu> --skip-modes
```

`--ports` are your device's three ports; the defaults are the POP 4's `80,8871,9999`, so a device
on other ports fails at `connect` until you pass its own. On USB, `--usb-interface` and
`--usb-endpoint` do the same for the control interface number and stream endpoint (defaults `0`
and `0x81`). Then drop `--skip-modes` only when you are ready to light each emitter once.

**Offline replay:** scan a static scene with recording on, save the project, and replay the pass:

```bash
scancraft --replay-pass <project folder | .scancraft | .scancraftz> <pass id> [--all-frames] [--out <folder>]
```

It decodes the recording with the pass's calibration and settings and compares the poses with the
live `tracking.csv` (the simulator and the POP 4 reproduce to < 0.0001 mm). Your format needs the
decoder arm in `apps/scancraft/src/replay.rs` first.

**Exit:** the kit passes on the real device with modes enabled (or the emitters are explained as
deliberately skipped), and a recorded pass replays.

### Phase 5 — App

1. Register the driver in `apps/scancraft/src/app.rs` (one line plus the `use`).
2. Build the app and start it. Connect stage: your scanner appears; connect over each transport.
3. Scan a **static** object: preview aims, Start begins frames, tracking reports a stable pose,
   Stop ends the capture and the pass keeps its points. The pass's capture record shows whether
   frames were tracked or dropped.
4. Scan a **moving** scanner (handheld) around a matte object at the recommended distance: the
   tracker follows, fusion does not smear, loss is reported and re-locking works.
5. Clean / Align / Mesh / Export: import a second scan, align, and make a mesh. If any of these
   behave differently from the simulator, the frames' calibration or frame convention is the
   first suspect (section 8).

**Exit:** an end-to-end scan → mesh in the app, done by someone who did not write the driver,
following the app's normal flow.

### Phase 6 — Contribute

- Driver code with tests; the conformance test stays green.
- A short guide in `docs/` (or a `README.md` in the crate) describing the device, transports,
  modes that work and modes that do not, with measured numbers.
- Sanitized capture notes under `docs/protocol/captures/` if the protocol is new.
- No proprietary binaries, raw captures, serial numbers, Wi-Fi settings or user names.
- If you publish a test scan set, follow `testdata/README.md`: a release asset, a SHA-256 in
  `testdata/sets.txt`, never a file in git.

---

## 5. Safety rules for real hardware

ScanCraft's own rules for the POP 4 (`docs/HANDOFF.md` §3) generalise:

- **One client at a time.** Close the vendor app and any other tool before ScanCraft or your
  probe talks to the scanner. Two clients can corrupt a stream or wedge the device.
- **Never kill a streaming process.** No `timeout` wrappers, no Ctrl-C, no closing the window
  mid-stream. Always end through the app's Stop or let the probe finish; then stop the stream,
  switch the emitters off and close the transport before dropping it.
- **Know what the conformance kit does to the device.** It is not passive: `scan_stream`,
  `pause_resume` and `recording` each start a stream and stop it after frames;
  `stop_during_start` starts one and stops it *before the first frame*; `disconnect_after_errors`
  disconnects while a stream is live; `declared_modes` powers every declared emitter. A stop
  before the first frame and a host-side close of a live stream are exactly the actions that
  wedged the POP 4's media server (AGENTS.md, 2026-11-01/10). On a device with unproven stop
  paths start with `--gentle` (or `--skip-check stop_during_start,disconnect_after_errors`), and
  keep `--skip-modes`/`--gentle` until the emitters are known.
- **Always stop cleanly.** `stop_scan` must send the vendor's stop and turn off lasers/projectors.
  Make `disconnect` do the same, and make `Drop` best-effort, but do not rely on `Drop` alone.
- **Recovering a hung device.** If no frames arrive twice in a row, or the control interface still
  answers but the media stream does not: stop everything, wait, then power-cycle or use the
  vendor's documented restart. The POP 4 can be soft-restarted through its control interface
  (`tools/scanner/scanner_reboot.sh`, `sync` + `reboot`, back in ~35 s); find the equivalent for
  your device and document it. Do not power-cycle while a stream is being written if the vendor
  warns against it.
- **No firmware writes, no flashing, no factory resets**, unless the owner explicitly asks for it
  and understands the risk. Analysis for interoperability does not need it.
- **No persistent device changes** (settings, calibration, network configuration) without the
  owner's explicit go-ahead. Prefer commands that reset themselves; if you must change something,
  record what was changed and how to undo it.
- **Keep stimulus off when not scanning.** Lasers and bright projectors: switch them off at stop
  and never leave a mode running while you edit code. If your device has interlocks or eye-safety
  instructions, follow them.
- **Do not move the scanner or the object during a stream** unless you are testing tracking; it
  corrupts the reference to the vendor capture.

---

## 6. Legal and privacy

- Analyse only hardware and software the owner may examine, for **interoperability** and research.
  Respect the vendor's licence terms; do not redistribute their binaries, SDKs or content, and do
  not bypass technical protection measures where the law forbids it. If an official SDK exists,
  use it under its licence.
- The ScanCraft repository is public. **Never commit:** serial numbers (use a placeholder such as
  `D00000000B0S00E1B`), user or machine names, e-mail addresses, MAC addresses, Wi-Fi SSIDs or
  passwords, vendor licence keys, raw captures, or proprietary binaries.
- Sanitize captures before quoting them: redact serials and network configuration, and keep the
  raw file outside the repository. The POP 4 work replaced the serial with a placeholder in every
  note and blanked the calibration files' serial field.
- Test data: personal recordings stay out of git and off GitHub; shared sets are release assets
  with a SHA-256 (`testdata/README.md`).

---

## 7. Prompting your agent

Paste this (filling in the blanks) into a fresh session at the repository root:

> You are adding support for **<scanner model, firmware, connection>** to ScanCraft. Read
> `docs/guides/adding-a-scanner.md` first, then `AGENTS.md`, `docs/HANDOFF.md` §1 and §3, and
> `crates/scancraft-driver/src/{traits,types,modes,recording}.rs`. Work on a new branch
> `agent/<scanner>-driver` and keep a copy of `docs/guides/scanner-bringup-checklist.md` up to date
> as your progress report. Start at phase 0: inventory the scanner, the vendor software and its
> logs, and look for an official SDK or an existing open-source driver (check the licence). Then
> phase 1: capture discovery, preview, start, stop and one stream; write sanitized notes with
> evidence for every claim and mark hypotheses. Do not write driver code before phase 2's probe
> produces correctly scaled geometry from a flat target and a known object. Follow the safety
> rules literally: one client at a time, never kill a streaming process, always stop cleanly, no
> firmware writes. Copy `crates/scancraft-driver-template` for the new crate, run
> `cargo test --release -p scancraft-driver-template` and, once the crate exists, its own
> conformance test (`cargo test --release -p scancraft-driver-<vendor>`) as you go, and finish
> only when the conformance kit passes on the real device, a recorded pass replays, and the app
> scans a
> static and then a handheld object end to end. Report at the end of each phase: what is
> confirmed, what is inferred, what is blocked and what you need from me (a capture, a scan, a
> power cycle).

Rules that keep the agent useful: one phase at a time, evidence over guesses, and ask for the
human actions only the owner can do (attach the scanner, start the vendor app, power-cycle it)
instead of assuming them.

**Progress reporting:** fill in the checklist after each phase — date, what was proved, the
command that proved it, the evidence file, and the exit criterion met or not. That is what a
reviewer reads.

---

## 8. Troubleshooting

**Depth looks wrong / the point cloud is a mess**

- *Units.* Check `scale_mm`: a raw count must be millimetres after multiplying. A cloud 10x or
  1000x the real size is raw counts or metres. The conformance kit's `scan_stream` check catches a
  median depth outside `recommended_distance_range_mm`; that is usually this.
- *Endianness.* If depth values look byte-swapped (huge or tiny numbers in bands), the device may
  send big-endian `u16`. Verify with one known flat target.
- *Depth axis.* Some sensors send range along the ray, not z along the optical axis. With
  `z = range * cos(angle)` the difference is small in the centre and grows at the edges; if planes
  are bowed, check the device's convention.
- *Rectified vs raw intrinsics.* Raw (distorted) images need the matching camera model or
  rectification; using the rectified model on raw pixels warps the cloud. The POP 4 notes
  (`docs/protocol/reconstruction.md`, the driver's `calibration.rs`) show the difference.
- *Which stream carries depth.* On the POP 4 the format the vendor app used for a "depth" view
  was a stereo IR pair, not depth; the on-device depth was a different format. Do not assume the
  first stream is depth — verify by back-projecting it.

**Frames arrive in bursts / the tracker stutters**

- The app drains the frame queue and always processes the newest frame (`worker.rs`), so bursts
  from a buffering transport are tolerated but cost frames. If the device sends frames in pairs
  (the POP 4 delivers pairs +14 ms apart), either present each pair as one `SensorFrame` (two IR
  images) or send both and let the tracker drop the older one.
- A slow consumer must never stall the transport: copy the frame out and let the reader continue.
  If the vendor's library blocks when the consumer is slow, decouple with a bounded queue and
  drop the oldest.

**Colour is not paired with depth**

- The timestamps must be on the **same device clock**. If colour and depth come from separate
  clocks, map them once (offset + drift) and use one clock in `SensorFrame::timestamp_ms` and
  `ColorFrame::timestamp_ms`. The POP 4's pairing bug came from arrival-time pairing
  (`docs/architecture/scan-modes.md`); pair by device timestamp, not by arrival order.
- The colour camera needs its own intrinsics and the extrinsic from the depth camera for texture
  projection; without them the app can still store the images.

**Tracking slides or loses the object**

- Calibration/units first: correct scale but wrong intrinsics still produces a plausible cloud
  that slides.
- The depth window must contain the object. A near limit cutting through the object biases
  tracking towards "no motion" (measured on the POP 4, `AGENTS.md` 2026-11-28); widen
  `recommended_distance_range_mm` or the app's min/max window.
- A flat, featureless scene cannot be tracked geometrically; the POP 4 work added a visibility
  check after the tracker accepted frames sliding along a table (`AGENTS.md` 2026-11-01). If your
  scanner's frames are geometrically correct and tracking still slides, check that consecutive
  frames are not duplicates and that timestamps actually advance.

**A mode hangs or the device stops answering**

- The POP 4's media server wedged twice and needed a power cycle until a soft reboot through the
  control interface was found; the triggers were killing a stream mid-capture and closing a
  stalled stream from the host. The start order also mattered (display type before output format).
  Look for the same class of ordering bug: some devices need device configuration to finish before
  the stream starts.
- Never debug this by repeatedly killing processes. Stop cleanly, reboot the device, and change
  one thing at a time.

**The vendor's control values are wrong or ignored**

- The POP 4's CGI stopped decoding `%2F` in a firmware update, so register writes silently went
  to a junk file. Verify a command was accepted from the device's own log (the POP 4's DSP logs
  every message) rather than assuming.
- Check whether a setting must be sent before or after the stream starts; several cameras ignore
  exposure changes made after start, or reset them on a mode change.

**The conformance kit fails and the reason is unclear**

- Read the check name and detail; each maps to one contract above.
- `scan_stream` failing on "median depth outside the declared working range": fix the unit or
  `recommended_distance_range_mm`, or point the scanner at a target inside the range for the test.
- `declared_modes` failing on "declared Available but start_scan failed": either the mode needs a
  precondition (markers, a turntable, the vendor's "arm" command) — document it and mark it
  `NotImplemented` until it works — or the mode table is too optimistic.
- `pause_resume` failing on frames after pause: frames already queued in your channel or the
  transport must be discarded while paused.

---

## 9. Reference

| Path | What |
| --- | --- |
| `crates/scancraft-driver/src/traits.rs` | the two traits |
| `crates/scancraft-driver/src/types.rs` | info, capabilities, config, errors |
| `crates/scancraft-driver/src/modes.rs` | mode vocabulary and availability |
| `crates/scancraft-driver/src/mock.rs` | a full fake device, including recording and turntable scenes |
| `crates/scancraft-driver/src/conformance.rs` | the kit |
| `crates/scancraft-driver-template/` | the commented fake to copy |
| `crates/scancraft-driver-revopoint/` | the POP 4 driver (worked example; its source comments and `docs/protocol/` explain each layer) |
| `crates/scancraft-core/src/frame.rs` | frame types and back-projection |
| `crates/scancraft-pipeline/src/lib.rs` | mode → depth source / pose estimator |
| `apps/scancraft/src/app.rs` | registration and the device/scan flow |
| `apps/scancraft/src/replay.rs` | recorded-stream replay and its format switch |
| `docs/HANDOFF.md` §3 | scanner safety rules |
| `docs/architecture/scan-sessions.md` | projects, passes, capture records |
| `testdata/README.md` | shared real-scan test sets |

Useful commands:

```bash
# template
cargo test --release -p scancraft-driver-template
cargo run --release -p scancraft-driver --example conformance -- --driver mock

# your driver
cargo test --release -p scancraft-driver-<vendor>
cargo run --release -p scancraft-driver --example conformance -- --driver <vendor> --transport wifi:<ip> --skip-modes

# the app (after registering the driver)
cargo run --release -p scancraft

# the workspace, once at the end
cargo test --release --workspace
```
