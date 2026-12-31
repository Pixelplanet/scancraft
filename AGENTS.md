# Project: ScanCraft (open 3D scanner software) and its Revopoint POP 4 driver

## Start here

0. `docs/STATUS.md` — one page: what is done, what is open, grouped for planning.
1. `docs/HANDOFF.md` — where the project stands, first steps on a new machine, the rules for
   talking to the scanner, the next tests.
2. `docs/architecture/scan-modes.md` — every scan / tracking mode and its measured status.
3. `docs/protocol/device-internals.md` — how the scanner really behaves; check it before changing
   anything in the driver.
4. `docs/README.md` — map of all documents and which older ones are superseded.

## Purpose

ScanCraft is vendor-neutral 3D scanning software in Rust (capture, tracking, alignment, cleanup,
meshing, export). Scanner support lives in driver crates. The first driver is for the
**Revopoint POP 4** over Wi-Fi, written from our own analysis of how **Revo Scan 6** talks to
hardware we own (interoperability). That analysis is where this repository started, which is why
the tooling notes below are about reverse engineering:

1. **Transport** — HTTP CGI for control (`zx_cmd.cgi`) and media (`zx_media.cgi`), UDP discovery.
2. **Framing** — media packets (magic, length, QuickLZ or JPEG payload, in-band header).
3. **Session** — discovery, calibration download, per-mode start and stop sequences.
4. **Payload formats** — the plane layouts of each stream format.

All four are answered for Wi-Fi and implemented in `crates/scancraft-driver-revopoint`; USB is open.

## Hardware & Software Under Test

| Item | Detail |
| --- | --- |
| Scanner | Revopoint POP 4 |
| Host software | Revo Scan 6 — native C++/Qt Windows app (not Electron) |
| Install path | `E:\Revopoint\Revo Scan 6` |
| Connectivity | USB and WiFi (scanner can join a network); WiFi enables traffic capture from the host |

### Relevant binaries in the install

| File | Why it matters |
| --- | --- |
| `3DCamera.dll` | Core scanner/device SDK — most likely home of the protocol implementation |
| `httpFileTransfer.dll` | HTTP-based transfer paths (possibly WiFi upload/control) |
| `btaccessories.dll` | Bluetooth accessory communication |
| `libssl-3-x64.dll`, `libcrypto-3-x64.dll` | TLS/crypto — indicates encrypted transports in some paths |
| `common.dll`, `controlbase.dll`, `controlcomponent.dll` | Likely shared control/command logic |
| `3DGSScene.exe` | Main UI executable (entry point for module loading) |

## Tooling

### REA (Reverse Engineer Anything)

- Upstream: <https://github.com/morluto/rea> (MIT)
- Installed globally via npm: `rea-agents` v6.4.0
- Executable: `%APPDATA%\npm\rea.cmd`
- Provides MCP tools for static analysis (binaries, .NET, JS/Electron, captures),
  process capture, and evidence-backed reports.
- Available native analysis provider on this machine: **Ghidra (Windows P0)**,
  which accepts approved x86/x86-64 PE `.exe`/`.dll` targets.

Useful commands:

```powershell
rea doctor                                     # environment readiness
rea capabilities                               # what providers/operations are available
rea inspect-artifact "E:\Revopoint\Revo Scan 6\3DCamera.dll"
rea analyze "E:\Revopoint\Revo Scan 6\3DCamera.dll"
rea search <pattern> --binary "E:\Revopoint\Revo Scan 6\3DCamera.dll"   # strings/procedure names
rea function <address> --binary "E:\Revopoint\Revo Scan 6\3DCamera.dll"
rea xrefs <address> --binary "E:\Revopoint\Revo Scan 6\3DCamera.dll"
```

### Traffic capture

- **USB**: USBPcap + Wireshark while Revo Scan 6 connects/starts a scan.
  Capture device enumeration first, then an idle session, then a scan session.
- **WiFi**: put scanner and PC on the same network (the scanner can also be
  reached over WiFi for capture). Find the scanner's IP via the Revo Scan UI,
  router DHCP leases, or `arp -a`; then Wireshark on the Wi-Fi adapter filtered
  by that IP. Use `Get-NetTCPConnection` / `netstat -anob` (elevated) to map
  ports to `3DGSScene.exe` and its helper processes. Note whether traffic is
  plaintext or TLS (OpenSSL DLLs are present, so assess encryption early).

### Other useful tools

- `strings` / Sysinternals `strings64` for quick embedded-string triage.
- Sysinternals Procmon for file/registry/network traces of Revo Scan 6.
- `netstat -anob` (elevated) while the app talks to the scanner.

## Deliverables (original protocol-analysis list; see docs/README.md for what exists now)

1. `docs/protocol/overview.md` — transports, discovery, ports/endpoints.
2. `docs/protocol/framing.md` — byte-level packet structure with annotated hex.
3. `docs/protocol/commands.md` — request/response opcode catalogue.
4. `docs/protocol/captures/` — sanitized capture notes (no personal data).
5. Minimal reference client (language TBD) that performs handshake + one scan.

## Working Rules

- **Several agents work in parallel. Each one works in its own git worktree on its own branch,
  never in the shared checkout** (others' uncommitted changes show up there and get mixed into
  commits). Start with
  `git fetch origin && git worktree add ../scancraft-<task> -b agent/<task> origin/dev`, work
  and build only there, with its own `CARGO_TARGET_DIR` (e.g. `../scancraft-target-<task>`).
  Finish by rebasing on `origin/dev`, running the tests of what you touched, and pushing
  `agent/<task>`; merge into `dev` only when the user says so. Remove the worktree afterwards
  (`git worktree remove`). Commit author: `Pixelplanet <Pixelplanet@users.noreply.github.com>`.
- **Branches:** `dev` collects finished, reviewed work. `main` only receives `dev` after it has
  been tested (tests, a local or CI build, a look at the app), with the user's OK. Every push to `main`
  runs `.github/workflows/windows.yml` on GitHub (workspace tests + zip and installer as workflow
  artifacts; free on standard runners for this public repo); a tag `v*` also publishes a GitHub
  release with them. Pushes to `dev` do not build on GitHub: test builds of `dev` run on the agent pool.
- Analyze only software and hardware we own or are authorized to examine;
  purpose is interoperability and research (see REA's `DISCLAIMER.md`).
- Record evidence (file offset, function address, capture frame number) for
  every protocol claim. Distinguish confirmed facts from hypotheses.
- Do not commit proprietary binaries or raw captures containing personal data.
- Keep notes in this repo (not just chat) so other agents can continue.
- **Test data stays out of the repository and off small system drives.** Recordings
  (`SCANCRAFT_RECORD_DIR`), stream dumps, packet captures, evaluation output and scratch builds go
  to one data folder outside the repo (on the original development PC: `E:\Claude`, with
  `recordings\<date>-<name>`, `captures`, `build`; the notes refer to those paths). Streams are
  several MB per second: on 2026-11-01 test scans filled a whole drive. Delete recordings that are
  no longer needed. Point `CARGO_TARGET_DIR` at a drive with room (a full build is several GB).
- **Shared test sets are release assets, never git files.** Data that every machine and pool
  sandbox needs (so far `revo-shell-v1`, the three Revo scans of the shell part) is published as
  a GitHub release asset, listed in `testdata/sets.txt` and fetched with
  `tools/testdata/fetch.sh` (checks the SHA-256, prints the `SCANCRAFT_ALIGN_DATA` line). A
  published set is never replaced: a change is a new set name. How to use and publish one:
  `testdata/README.md`. Personal recordings, captures and evaluation output still stay out of git
  and off GitHub.
- **Scanner safety rules** (one client at a time, never kill a streaming process, how to recover a
  hung media server): `docs/HANDOFF.md` section 3. They are mandatory.
- **Public repository.** No device serial numbers, user names, e-mail addresses, Wi-Fi
  configuration or raw captures in commits. The serial in the notes is a placeholder
  (`D00000000B0S00E1B`; the real one also ends in the model code `0E1` + `B`).

## Status / Next Steps

Kept in `docs/HANDOFF.md` (sections 1, 5 and 6) and `docs/architecture/scan-modes.md` (section 4).
In short: every POP 4 mode works on a static scene on firmware v5.3.99; scanning with a moving
scanner is the next thing to test; Global Marker workflow, Auto Turntable and the factory laser
model are not built; USB works on Windows in the driver (phases 0-3: discovery, connect,
Full-field HD without colour) and a scripted app run over USB worked (find, connect, preview,
scan, save, exact replay); plug/unplug, a moving-scanner scan and the review findings
(`docs/reports/2026-12-03-usb-phase3-review.md`) are open.

## Session Log

- 2026-10-12 — Installed `rea-agents` v6.4.0 globally; confirmed Ghidra Windows
  provider. Inventoried `E:\Revopoint\Revo Scan 6`. Identified likely protocol
  binaries. (Scaffolding commit.)
- 2026-11-01 — Live sweep of `zx_media.cgi` output formats: fmt 1/type 2 (what the app used) is a
  stereo IR pair, not depth; the old `decode_pop4_stereo_frame` invented depth from brightness.
  On-device depth confirmed in speckle mode (fmt 3/type 4 = z16‖IR-L‖IR-R, ~6.5 fps, table plane
  0.26 mm RMS with rectified `pL` intrinsics). Driver rewritten (`media.rs`, `calibration.rs`,
  `device.rs`); `DepthMap` now carries `PinholeIntrinsics` + `to_point_cloud`. Laser-line modes
  return an error until host-side triangulation exists. Notes:
  `docs/protocol/captures/2026-11-01-media-stream-layouts.md`.
- 2026-11-01 (later) — Tracking/fusion rewritten (`crates/scancraft-slam`): point-to-plane ICP
  (6-DoF, coarse-to-fine 30→2 mm gates, Huber) against a voxel-map world model; candidate
  guesses = IMU rotation applied as an orbit about the observed surface, constant velocity,
  last pose; lost frames are never fused; fusion merges into existing surfels so holding still
  adds nothing. POP 4 IMU mounting found from data: IMU x,y,z → scanner +X,+Z,−Y (accelerometer
  "up" vs table normal over a handheld sweep, median 16.7° vs ≥41.8° for every other axis
  mapping; `examples/imu_extrinsic_search.rs`). Reported via `DeviceInfo::imu_to_sensor`.
  Handheld recording (raw capture kept out of git): 58 frames tracked through ~50° of orbit,
  top view shows both cup rims as single rings; tracking then lost on a dark towel and on
  never-scanned desk areas (legitimate). Replay tool: `examples/replay_track.rs`
  (env FRAMES, TOP_VIEW, FUSED_PLY, NO_IMU). Meshing fixed by a subagent (welded MC, sparse
  SDF, Taubin smoothing, QEM decimation); default cell 1.0 mm.
  Open: IMU quaternion convention (body→world assumed; replays don't separate the two),
  fine IMU extrinsic, relocalisation after loss away from the model, loop closure/drift.
- 2026-11-01 (later) — User reported points being placed wrongly without "lost" showing.
  Cause: point-to-plane acceptance (inlier ratio + residual) passes frames that slide along the
  table. Added a visibility check (`Tracker::register_depth`): project the model into the new
  depth image; the fraction of comparable model points clearly *in front of* the measurement
  must stay ≤ 15 %. On the handheld recording good frames score 1–13 %, the previously accepted
  bad frames 50–57 score 70–90 % and are now rejected; re-lock at frame 78 scores 9 %. Viewport
  pill now says "Tracking lost · aim back at the scanned area" / "Slow down". POP 4 frames
  arrive in pairs (device counter +56 / +255 ms). kiddo ImmutableKdTree panics on exact
  coordinate ties; targets get ~1 µm deterministic jitter.
- 2026-11-01 (later) — Modes: research subagent wrote `docs/protocol/modes.md` from Revo's
  decoded `deviceScanParam.json`, Revo's own logs (`%LOCALAPPDATA%\Revopoint\RevoScan6\logs`)
  and disassembly. New `scancraft_driver::{LightSource, TrackingMode, ObjectType, ModeSupport}`
  (Revo numeric values); `ScanConfig.{light,tracking,object}`; capabilities report availability.
  POP 4 driver now uses Revo's exact Full-field HD sequence per object preset (0x707 window,
  0x911 exposure, 0x903 gain*0x10 [gain code inferred], 0x910 7000, 0x705 threshold, 0xa04
  fusion). Verified: depth identical with/without the old VCSEL commands (firmware drives the
  coded projector itself in fmt 3/type 4); live plane RMS 0.205 mm at 6.4 fps with the General
  preset. Tracker: keyframes (stored + fused only when moved ≥3 mm/2°), discard/restore +
  rebuild, relocalisation against keyframes (IMU-orientation-ranked, centroid-seeded), tentative
  until the next frame confirms, stricter thresholds; visibility conflict limit 12 %, depth-edge
  pixels excluded. Raw recording: env `SCANCRAFT_RECORD_DIR`. Old `LaserSourceMode` /
  `ScanTrackingMode` to be deleted once the UI is migrated.
- 2026-11-01 (evening) — Parallel mode work merged into `feature/scan-modes` (projects/alignment,
  markers, colour, laser lines, VCSEL, Hybrid, splatting, turntable/noise). **Scanner media-server
  wedge:** twice the POP 4's `zx_media.cgi` stopped answering (control CGI still fine) until a
  power cycle. Triggers seen: a capture killed mid-stream (shell `timeout` wrapper) during heavy
  parallel use, and a Hybrid HD stream that stalled mid-frame and was then closed by the host.
  Rules: one scanner client at a time (lock), always end streams via stop/`close_stream_all`,
  never kill a streaming process, and treat Hybrid HD streaming as unsafe until the stall is
  understood. `0xb04` gates the selected projector (laser modes: 1 = lasers on; Full-field HD
  needs 1) — see `docs/protocol/laser.md`. VCSEL (one lit IR plane, likely wrong stream) and
  Hybrid (stream stalls) remain NotImplemented; a Wireshark capture of Revo Scan starting those
  modes on a fresh scanner is the recommended next step.
- 2026-11-02 — Revo Scan 6 capture analysed (`docs/protocol/captures/2026-11-01-revo-modes-capture.md`):
  UDP discovery `{intent:0}` → port 8080 (Find Scanners fixed), Revo's per-mode start sequences,
  exposure slider = `0x488 1`/`0x911`/`0x903`/`0xb07 0` (no measurable effect in Full-field HD;
  device rates fmt 3 at 5 fps, we get 6.5). **VCSEL:** Revo's stream has a lit stereo pair and our
  host stereo works on it offline; live we still get one lit camera, and every VCSEL run needs a
  Full-field session first (vcsel.md §5). **Hybrid:** one complete frame, then silence, and the
  media server wedged (power cycle); Revo's continuous Hybrid stream decodes fine with our pipeline
  (~21 fps, plane RMS ~0.2 mm). [H] Hybrid needs the VCSEL armed/selected first (hybrid.md).
  Static marker scene: 0 lost frames, 15 ms per frame. Test data now lives under `E:\Claude`.
- 2026-11-10 — **Firmware is now v5.3.99.20261010** (Revo Scan updated it on 2026-11-07). Read
  `docs/protocol/device-internals.md` first: the control CGI is a root shell (`system_cmd` +
  `download`), the DSP logs the meaning and result of every `rk_preisp` message to the kernel
  log (`tools/scanner/dsplog_start.sh` / `dsplog_get.sh`), `sync` + `reboot` restarts the
  scanner in 35 s and clears a hung media server (no power cycle), and a format change reloads
  the DSP. Root causes fixed: (1) the new CGI does not decode `%2F`, so every register write of
  the driver went into a junk file; (2) display type must be set before the output format
  (Hybrid's "one frame then hang"); (3) setup must follow the first frame. One start/stop
  sequence for all modes now (`device.rs::start_stream`), per-mode messages as Revo sends them
  on this firmware. Working end to end (static scene, `examples/mode_check.rs`): Full-field HD,
  VCSEL Rapid (JPEG slot stream, lit exposure chosen by brightness) and Hybrid HD, each with
  Feature and Color tracking, Full-field also with Marker / Global Marker. Exposure and gain work
  (`manual_exposure: true`). IMU is off on this firmware (`has_imu` now read from the device).
  Open: laser lines (too faint, new format-7 stream, `laser.md`), GPU stereo, Hybrid colour
  pairing, handheld tests. Mode overview: `docs/architecture/scan-modes.md`.
- 2026-11-10 (later) — All POP 4 combinations of Revo's table now run end to end on a static
  scene (`mode_check`, see `docs/architecture/scan-modes.md` for numbers). Laser lines: Revo's
  Marker-mode sequence read from the DSP log during a Revo scan; the marker tracker detects dots
  in the raw laser frames; Dark preset (fill LED >= 20); laser planes calibrated once per scanner
  and stored in `%LOCALAPPDATA%/ScanCraft/laser_planes_*.json` (17 of 30 cross planes so far).
  Cross Lines + Color runs on the lines + dots stream (format 7, `streams/lines_dots.rs`,
  `pipeline/dots.rs`: track on the dots, fuse the lines). Stereo: coarse-to-fine matcher
  (`scancraft-stereo/src/hier.rs`), VCSEL 148 -> 24 ms, Hybrid 210 -> 57 ms per frame. Driver:
  a slow consumer gets the newest frame (fixed colour pairing). Not done: any test with a moving
  scanner for VCSEL / Hybrid / lasers / Color, Global Marker two-step workflow, Auto Turntable,
  `metroExtra.bin` (factory laser model), IMU on firmware v5.3.99.
- 2026-11-17 — Published to `github.com/Pixelplanet/scancraft` as one squashed commit (the earlier
  history stays on the original PC); serial number and user name replaced by placeholders. Added
  `README.md`, `docs/HANDOFF.md` (handover for work on another machine), `docs/README.md`
  (document map with trust levels), status banners and closing sections on the older notes
  (`vcsel.md`, `hybrid.md`, `laser.md`, `modes.md` section 8, the first protocol write-ups). A
  statically linked Windows build of the app and the main check tools is attached to the GitHub
  release. No scanner tests in this session (scanner offline).
- 2026-11-24 — Merging and AI plan (`docs/architecture/merge-and-ai.md`, user decisions in §1;
  research in `docs/research/2026-11-24-*`). Licence files added. Alignment rebuilt and tested on
  three Revo Scan scans of a thin shell part (one outside, two inside, which share only the rim
  with the outside): exact k-d tree (kiddo mis-handles exact ties), table veto, wall-aware
  ("shell") quality with piercing and slide checks, `align_robust`, `align_all` pose graph
  (composes S1↔S2 through S3), `refine_shell`; object isolation `scancraft-fusion::segment_object`
  used by default. App: Align All, Refine preview, stale cleaned/mesh fixes, Isolate Object, Import
  Scan (PLY/OBJ/STL), Add Project. Checked against Revo's `marker_framework.mkf` marker positions:
  0.2–0.27° / ≤0.6 mm. Real-data test: `crates/scancraft-align/tests/real_data.rs`
  (`SCANCRAFT_ALIGN_DATA`). Solid-model meshing (watertight wall, holes, marker removal) in progress
  in `scancraft-mesh`.
- 2026-11-24 (evening, second PC) — Branch `feature/clean-per-pass-meshing` on top of the
  solid-model commit. Native file dialogs (`file_picker.rs`). Stage order Connect → Scan → Clean →
  Align → Mesh → Export; Clean per shown pass (`ScanPass::edit`, saved as `pass-<id>/cleaned.ply`
  + observation counts), the single "cleaned cloud" removed. Meshing: the user's scan was rough
  because merged normals were 10–13° off the surface (points fine: ±0.04 mm between passes);
  new `implicit.rs` (normal refit, RIMLS, projection), `denoise.rs` (bilateral normal filtering),
  `holes.rs` (Liepa fill, written by a subagent), Fill Holes tool. Measuring tool
  `crates/scancraft-mesh/examples/mesh_project.rs`. Not wired yet: `solid::build_solid` in the
  app. See `docs/HANDOFF.md` §1 (top update). Test data stays in an untracked `Scans/` folder
  (excluded locally via `.git/info/exclude`).
- 2026-11-24 (late, original PC) — Branch merged into `main` (author e-mail rewritten to the
  noreply address). Workspace tests: 303 passed, 7 ignored. Review plus adversarial
  verification and an old-vs-new mesher comparison on the Revo shell scans; results and the
  user's new requests (project tabs, button placement, history timeline) are in
  `docs/open-issues.md`. Nothing fixed yet. Commit author must be the GitHub noreply address on
  every machine.
- 2026-11-25 (second PC) — Fixed open-issues 1.1 (cleaning drops stale merged model / mesh),
  1.2 (cleaned passes seed Same Position), 1.3 (leave-one-out stray filter in `implicit.rs`)
  and 1.6 (`mesh_project` defaults), with tests. Next per `docs/open-issues.md`: 3.1 (project
  tabs, confirm before discarding), then 2.2 (mesher destroys small relief).
- 2026-11-25 (second PC, later) — Fill Holes: patches are blended into their surroundings
  (`HoleFiller::blend_rings`, default 2) to remove the crease at stair-stepped rims; the direct
  fairing solve now covers holes up to 1.5 M new vertices (open-issues 1.7: a 1 193 mm hole fills
  in 28 s). `mesh_project` close-ups use a grazing light and take `--fill MM --blend N`.
- 2026-11-25 (second PC, mesher) — Open-issues 2.2 (`scancraft-mesh/src/implicit.rs`), measured
  on a synthetic relief and the two-pass shell project (the three Revo scans are on the original
  PC: check the moulded lettering there). Causes: grid corners beyond the support radius stayed
  unknown (holes along every step: wider kernel for those, `eval_corner`); "spacing" was the
  nearest-neighbour distance, below the real pitch, so the normal refit used ~10 points and relief
  was thrown out as outliers (`point_spacing` now from density); sparse second layers behind the
  surface at pen marks (`dense_layers`); the thin-wall side test trusted one normal (vote);
  rims followed the voxel grid (`round_open_edges`). Two-pass project at app defaults: 381 → 123
  boundary loops (old mesher 110), roughness 2.14° → 1.64° (old 2.65°). Three new tests.
  `mesh_project` prints loop sizes and takes `--zoom U,V,S`. Work in a shared checkout with
  another agent: use `git worktree` for your own changes.
- 2026-11-25 (second PC, mesher, later) — Mesh stage has a **Make Solid** tool (`Tool::MakeSolid`,
  ribbon group Create): `scancraft-mesh::solid::build_solid` on the working points as an undoable
  background job whose result becomes the mesh; settings cell size (0.4 mm) and marker removal.
  All points go in as one scan (no scan priority / sharp scans, no listed markers yet). On the
  two-pass shell project `solid_ply` takes 18 s and gives a watertight solid (wall 3.16 mm, 241
  holes filled, 7 marker sites). App test
  `make_solid_replaces_the_mesh_with_a_closed_solid_and_undo_takes_it_back`; not clicked through
  in the app.
- 2026-11-25 (second PC, later) — Project tabs (open-issues 3.1, `app_tabs.rs`): New / Open in a
  new tab, close and quit ask Save / Discard / Cancel, per-tab history; previews no longer mark a
  project changed. Script steps `newtab`, `tab:N`, `closetab:N` (`--auto`). Parallel agents on
  `scancraft-mesh` (open-issues 2.2, then Make Solid) and a new `scancraft-segment` crate (SAM 2.1
  on ONNX Runtime).
- 2026-11-25 (second PC, UI cleanup) — Open-issues 3.2 (`crates/scancraft-ui/src/kit`,
  `apps/scancraft`): one button rule via `Actions`/`action_row`/`dialog_footer`, `Button::Danger`,
  `confirm_modal`, `menu_item`, `close_button`, `note_with_tip`; wording glossary
  `docs/architecture/ui-wording.md`; notes shortened to 1–2 lines with tooltips, Fill Holes form,
  disabled buttons everywhere show their reason (`rb`, `edit_blocked`), tab strip ellipsises
  96–220 pt with a chevron overflow menu. New `--auto` steps `tool`, `closetool`, `size`,
  `rename`, `askquit`, `selectnode`, `rclick`, `hover` for screenshot checks.
- 2026-11-25 (second PC, branch `agent/history`) — Undo/Redo timeline (open-issues 3.3): shared
  layers make snapshots cheap, history bounded by 2 GiB / 200 steps, History button + timeline
  card with jump to any step (`ui_history.rs`). Open Project picked while busy now opens when free
  (1.4). Script steps `history`, `undo`, `removeplane`, `outliers`.
- 2026-11-25 (second PC, `scancraft-segment`) — Built `crates/scancraft-segment` (SAM 2.1 video
  segmentation on `ort` 2.0.0-rc.15 `load-dynamic` + `directml` + `api-24`, no CUDA/TensorRT) and
  example `segment_seq`: SHA-256 verification for all 4 `jax-image-tools/sam21-tiny-video-onnx`
  graphs + `constants.json` + ORT 1.24.4 / DirectML 1.15.4 DLLs; DXGI adapter enumeration +
  DirectML-vs-CPU self-test; Rust memory bank (conditioning + 6 recent frames, 16 object pointers
  with 1D sine temporal PE), point/box prompts + mid-sequence re-prompting; mask resampling,
  stability/IoU lost-object detection; `ColorCamera` + depth-buffer occlusion mask→3D projection +
  `MultiViewVoter`; `GeometricSegmenter` fallback. Verified: 15 model-free unit tests +
  `#[ignore]` live test (`sam2_live`, `SCANCRAFT_SAM2_DIR`). Measured on AMD Radeon 890M (iGPU,
  1024 px fp32, 6-frame 640×480 clip): self-test IoU 1.0000 vs CPU; seed 476.4 ms, tracked mean
  875.1 ms (vision_encoder 405.3 ms, memory_attention 397.5 ms, mask_decoder 23.4 ms,
  memory_encoder 24.4 ms) vs CPU 8 threads 1807.3 ms (~2.1× speedup).
- 2026-11-25 (second PC, `feature/scancraft-segment`, full app integration) — Wired `scancraft-segment`
  into `apps/scancraft`, `scancraft-color`, `scancraft-driver`, and `scancraft-pipeline`:
  `RgbKeyframe::new` encodes raw RGB frames to JPEG when needed; `MockDevice` emits calibrated RGB
  frames when `color_texture` is set; `PassPipeline::take_new_rgb_keyframes` streams keyframes live;
  `ScanCraftApp` enables `color_texture` by default on RGB-capable scanners and persists
  `pass-<id>/rgb/keyframes.json` + JPEGs; `ai_pack.rs` + consent modal handle opt-in download/folder
  install/removal and DirectML licence/telemetry notices; `Tool::AiSegment` provides split-view
  interactive prompting, SAM 2.1 propagation, multi-view depth-buffered 3D labeling, and Clean
  apply/undo; `worker.rs` + `camera_inset` add `Colour` view and experimental non-blocking live AI
  masking. Rebased on `main` (`2de56c0`); verified with unit tests across all touched crates,
  `#[ignore]` live SAM 2.1 app workflow test on Radeon 890M, and `--demo-project`/`--auto` GUI
  screenshot checks.
- 2026-11-25 (second PC, branch `agent/data-fidelity`) — Saving and exports: point PLY with
  normals and observation counts (`quality`), read back; project keeps every alignment quality
  field and the per-pass object labels (`pass-<id>/object.bin`), still format version 1 (all
  additions optional); imported passes named after the file stem or, for generic export names,
  their folder; Add Passes from another open tab (tab context menu); history entries in Title
  Case. merge-and-ai.md "Known gaps" updated.
- 2026-11-25 (second PC, branch `agent/solid-inputs`) — Make Solid takes the placed passes as
  separate scans with merge-weight priority, optional sharp top pass and the tracker's marker maps
  as listed markers (was: one anonymous cloud). Save All in the quit question. Script steps
  `open:DIR` and `apply`.
- 2026-11-25 (second PC, branch `agent/orient`) — Orientation tools (merge-and-ai.md §8):
  `scancraft-align` gained `horn.rs` (closed-form point-pair fit; `fit_pairs` is now the
  `align_point_pairs` start and drives a "Pick fit" read-out + nearly-collinear warning in the
  Point Pairs card), `fit.rs` (plane / cylinder grown from a clicked point over a `Surface`),
  `datum.rs` (3-2-1 datum frames onto world planes / axes), `orient.rs` (`auto_orient`:
  area-weighted normal histogram, main axis from wall normals, open-rim detection, base on the
  grid) and `scale.rs` (least-squares factor from measured lengths). App (`app_orient.rs`,
  `ui_orient.rs`): `move_project_frame` re-places every placed pass, the merged model and the
  mesh together; ribbon group "Orient" on the Align stage holds Auto Orient (Accept/Reject
  proposal), Orient by Datums and Scale from Lengths. New `--auto` steps `autoorient`,
  `rejectorient`, `tool:datums`, `tool:scale`, `datumkind`, `datumonto`, `datumflip`,
  `scaletrue`; `accept` also accepts an orient proposal. On the real two-pass shell scan Auto
  Orient chose "largest face" (no rim detected); see the follow-up entry for the corrected result.
- 2026-11-25 (second PC, branch `agent/orient`, follow-up) — Orient rework after looking at the
  first screenshots. Saved `merged.ply` files from before the saving/exports change and
  project-loaded clouds carry no normals (`[0, 0, 1]` placeholders), so the first Auto Orient
  result on the shell project (9.9°) came from placeholder normals;
  `app_orient.rs::with_real_normals` estimates them (only when >= 95 % are placeholders) for the
  orient / datum / scale tools, and the previews are lit with the grid under the part. With real
  normals Auto Orient on the two-pass shell says: up from "largest face", turned 44.6°,
  6 face directions, no main axis, no rim. No rim is right for that merge: measured with the
  new `crates/scancraft-align/examples/orient_ply.rs` (`rim_report`) the best border plane has
  35.6 % of the boundary points at 4.13 mm RMS and 2011 of 8764 samples beyond it. Rim boundary
  share limit lowered from 50 % to 30 % (pass 2 alone failed only that, at 47.5 %), with a
  holed-dome test. Datums card: count / diameter ("Ø") and the fit RMS on separate rows, clear of
  the remove button; Scale: length labels beside the segment, clear of the markers. New `--auto`
  steps `toolapply`, `datumtol:<mm>`. Tests after rebasing on `dde8819`: `scancraft-align`
  50 + 2, app 76. Not seen on screen: the "Little to go on" warning (no test input has fewer
  than two face directions). Known rough edge: the Datums card scrolls its hint line when a plane,
  an axis and a conflict message are all shown, although the window has room.
- 2026-11-25 (second PC) — `agent/orient` reviewed and merged. Fix: Make Reference and deleting the
  reference pass only relabel the reference (`rebase_project`); they no longer rebuild the frame
  around it at the origin, which silently undid Auto Orient / Datums and dropped the merged model.
- 2026-11-25 (second PC, branch `agent/sam-fast`) — Fast 512 px SAM 2.1 live tracking for iGPUs
  (`tools/sam2/export_sam2_video.py`, `validate_sam2_video.py`, `scancraft-segment`, `apps/scancraft`):
  exported static-memory 512 px variants (`mem4`/`mem2` in `fp32` and `fp16` encoders+attention /
  `fp32` decoder, zero control-flow ops) from `facebook/sam2.1-hiera-tiny` (`de431c404385`); fixed
  antialiased scaled-triangle RGB downsampling + uint8 rounding in `preprocess.rs`; added `ModelVariant`,
  `static_memory_blocks` / `memory_attention_mask` (`-10000.0`), `no_memory_embedding`, projected pointer
  PE, and `Sam2VideoSegmenter::load_fastest_variant` (self-test + timing selector). Measured on Radeon
  890M DirectML (`bedroom` 960×540 & `blocks` 1280×720): `1024-fp32` 1004–1034 ms/frame (1188 MB RSS) →
  `512-mem2-fp16` **106–111 ms/frame (~9.4× faster, 361–362 MB RSS)**, passing PyTorch `>= 0.99` worst
  IoU gate on both sequences (`bedroom` mean 0.9977/worst 0.9925; `blocks` mean 0.9984/worst 0.9960);
  `512-mem2-fp32` (124–128 ms) and `512-mem4-fp32` (144–159 ms) also pass both sequences. Wired live
  capture (`worker.rs` + `ai_pack.rs` + `ui_ai.rs`) to `load_fastest_variant` while keeping 1024 px for
  post-scan `Tool::AiSegment`; release files staged under `%LOCALAPPDATA%\ScanCraft\ai\release-staging\`.
- 2026-11-25 (second PC, branch `agent/ai-test-scene`) — Multi-object AI segmentation test scene &
  deferred live-AI todo: upgraded `MockDevice` (`crates/scancraft-driver/src/mock.rs`) to raycast a
  synchronized Depth + IR + calibrated RGB turntable desk scene (terracotta fluted vase, cobalt-blue
  canister, sage-green block on a ringed `z = 0` platter, including `rgb_image` in `start_preview`);
  added `apps/scancraft/examples/make_ai_test_project.rs` to generate a ready-to-open `.scancraft`
  project outside the repo (`%LOCALAPPDATA%\ScanCraft\ai\test-projects\ai-desk-scene`, 201 452 fused
  points at 0.8 mm + 18 calibrated `640×512` RGB keyframes); logged deferred live-AI Scan-stage
  improvements (pre-capture gating, hold on lost mask, reset/exclude controls) as §3.4 in
  `docs/open-issues.md`. Verified `scancraft-driver` (3), `e2e_pipeline_test` (1), `scancraft` (79),
  and `#[ignore]` `sam21_isolates_vase_in_multi_object_desk_scene` (1 click keeps 37 093 / 132 060
  vase points with 0 turntable, 1 canister, and 262 block boundary points).
- 2026-11-26 (branch `agent/revo-markers`) — Revo's `marker_framework.mkf` decoded and used.
  Layout verified on the three shell-part projects (u32 version 3, u32 count, 104-byte records:
  centre f64x3 @0, unit normal f64x3 @24, radius f32 @92; on-preview markers 0.24–0.28 mm median
  from `raw_preview.ply`, normals 1.4–2.1° median from the surface; markers off the preview are on
  blocks Revo cropped): `docs/protocol/revo-marker-framework.md`, reader
  `scancraft_io::read_marker_framework`. Marker maps moved from the session-only
  `ScanCraftApp::marker_maps` into `ScanPass::markers` (`PassMarker`: centre, optional normal and
  radius), saved as optional `pass-<id>/markers.json`, kept through tabs, undo, Add Project / Add
  Passes, deletion and scaling. Import Scan reads an `.mkf` next to the file (toast says how many;
  a broken one only warns). Make Solid uses a listed normal and only markers within 3 mm of the
  pass's points. `real_data.rs` now judges poses against the marker fit (keys `<scan>_markers`,
  or the `.mkf` beside a raw scan): 0.19–0.27° / 0.36–0.81 mm measured, limits 0.5° / 1.2 mm.
  Tests: `scancraft-io` 29, `scancraft-align` 53 + 4 real-data (ignored, all pass), `scancraft-mesh`
  51, `scancraft` 85.
- 2026-11-26 — Project file format, step 1 (library only, branch `agent/project-file`):
  `<name>.scancraft` project file (old `project.json` folders still open; saving one leaves a
  stub older versions refuse), `.scancraftz` bundles (ZIP64, stored, project file first, SHA-256
  manifest, contents filter, save-back with raw copies of unchanged entries), working folders
  with crash recovery, lock files. `crates/scancraft-io/src/{project,bundle,workdir,lock,fsutil}.rs`;
  status and what is left in `docs/open-issues.md` 4.1.
- 2026-11-26 (later) — Project file format, step 2 (app side, branch `agent/project-file`, not
  merged or pushed): Open Project… takes `.scancraft` / `.scancraftz` / `project.json`; bundle
  tabs work in a working folder (`apps/scancraft/src/storage.rs`, `app_project.rs`); the Save
  Project card saves as folder or bundle (Save As Project Folder / Save as Bundle… move the tab);
  locks taken on open and save; tab close and quit remove working folders; crash recovery
  question at start; bundle contents and working-folder root kept in
  `%LOCALAPPDATA%\ScanCraft\settings.json`; `scancraft.exe <path>` (`cli.rs`); single instance
  over loopback with a per-launch token (`single_instance.rs`); file association in
  `packaging/windows/install.ps1` / `uninstall.ps1` (not run). Not tested with a real window or
  double-click. Status in `docs/open-issues.md` 4.1. The user's report about marker depressions
  and cross-line laser artifacts on the top surface of the part was not addressed in this track.
- 2026-11-26 (original PC, branch `agent/mesh-fixes`) — **User ground truth:** the Revo shell
  part's top is perfectly smooth. Every feature on it in our meshes is either a marker sticker site
  or a cross-line laser artefact. The "moulded lettering" of open-issues 2.2 (and the line about it
  in the 2026-11-25 entry above) is a lattice of laser strays about 0.8 mm behind S3's inner
  surface; the two-pass scan's "moulded pad" is very probably a sticker.
  - **Reconstruct** prepares the merged points: `scancraft_mesh::prepare_points`, with the
    settings "Suppress scan artefacts" and "Remove marker stickers".
  - **Make Solid** gets `prep::drop_behind_strays` per scan, `equalise_scan_offsets` (no chained
    shifts) and `drop_rough_layers`, plus feature smoothing.
  - **Marker sites** (both tools):
    - the cut grows over Revo's empty ring;
    - partly covered sites are patched only where the scan has surface;
    - the ring fit falls back to a cubic where a quadric leaves a rough annulus;
    - fairing puts the patch on the fit plus the interpolated ring residual (no blend ring);
    - Revo entries with r < 2 mm are ignored.
  - **Screw holes:** a detected "hole" that opens into a bore wall is no marker, and the hole
    filler keeps through-holes.
  - **Results:** lattice relief 0.31 → 0.004 mm (Reconstruct) and 0.015 → 0.005 mm (solid); sticker
    discs +0.40 → +0.01 mm; the bracket screw hole is open in the solid (free radius 0.17 → 1.44 mm).
    Images are `E:\Claude\eval\mesh-fixes\compare_top.png` and `compare_bracket_hole.png`.
  - **Open:** see open-issues 2.3.
- 2026-11-27 (branch `agent/project-file`) — Shared-folder project files: save-conflict question
  (Save Anyway / Save As…), lock question for another PC (Take Over / Open Read-Only), Add Project
  with bundles, folder entries in the dialogs, second-start options named, unknown project-file
  fields kept, ZIP64 tests. Review fixes: a proposed free name taken meanwhile is never saved
  over, read-only bundle copies keep raw recordings and later fields, a bundle lock let go is
  taken back on save, project paths outside the project folder (absolute, `..`, UNC) are refused
  on open. Unit tests only, nothing tried in a window or Explorer. Status in
  `docs/open-issues.md` 4.1.
- 2026-11-27 (original PC, branch `agent/mesh-fixes`) — **User:** the round "depressions" at the
  marker sites are flat fills of the holes the stickers leave (in our solids and in Revo Scan's own
  result); the 0.1 mm rounded-rectangle line on the outside is the paint boundary under a white
  stripe, a real feature to keep. Fills now continue the curvature (`solid/sitefit.rs`): conic ring
  quadric (exact on spheres and cylinders), band slopes only above the noise and capped to the
  band's range, a plain ring fit elsewhere. Fairing: quality check again (M4, M36 left as meshed),
  kept and M1 sites faired on the mesh ring, a rim's rolled edge carried in only locally, smooth
  weights (no folds). Partial sites: the hull ignores the sticker, one stray casts no shadow.
  Reconstruct's spacing is the mean of the middle fifth over all points (stable). 13 new tests, all
  fail on 41e7b72. Open: the lattice suppression still depends on the support radius; see
  open-issues 2.4.
- 2026-11-28 (original PC, branch `agent/integration`) — Capture records for the scan day (metal
  part under scanning spray): every pass of a real scanner records its raw streams into the
  project (`pass-<id>/raw.bin`, `raw_rgb.bin`) through a non-blocking writer thread
  (`scancraft_driver::recording`; the old recording wrote inside the HTTP stream task), plus
  `capture.json` (build + git commit via `apps/scancraft/build.rs`, device with firmware from the
  scanner's announcement and only a serial hash, settings, setup commands sent, counts, events,
  turntable region), `tracking.csv` and `calibration/` (serial blanked); project notes; settings
  JSON with processing parameters and history; app log file (`logfile.rs`). Headless replay
  `scancraft --replay-pass <project> <id>` reproduces the live poses (< 0.0001 mm on the
  simulator and a POP 4 recording). Simulator: turntable scene (static table and wall, markers on
  the turntable, rectified IR pair, Marker tracking). Fixed: turntable plane fit took a plane
  tilted through disc and table (inliers 2 → 1 mm). Found: a depth window cutting the object
  biases tracking to "no motion". No scanner used. Notes: scan-sessions.md §7–8, HANDOFF §4,
  open-issues §4.2.
- 2026-11-28 (branch `agent/integration`, review fixes) — Capture-record review findings fixed,
  each with a test: recorder never truncates a file with data and waits for an earlier writer of
  the same file (Continue right after Stop); writers flush when idle (sync 10 s); pass ids of
  pass folders on disk are skipped (crash before save) and named on open; staged raw moves via a
  temporary name, failures keep the tab open and dirty; continued sessions that cannot append
  record into `raw-<n>.bin`; capture files at start and every 30 s; crash leftovers under
  `<work root>/captures` offered at start (Keep / Delete) and replayable; empty passes with a
  recording kept; replay per session (byte range, pipeline, settings); laser planes origin + start
  planes per session (`calibration/laser_planes-<n>.json`, `LaserLineDepth::without_cache`);
  added passes drop foreign raw references (`raw_source`); serial hash is HMAC with a per-PC key;
  POP 4 trigger-mode failure ends the stream; build.rs watches sources for `git_dirty`. Workspace
  tests 535 passed, 13 ignored; Revo e2e (Make Solid of the three Revo scans) passed. Scan-day
  build and checklist: `E:\Claude\build\scancraft-scanday\`.
- 2026-11-28 (branch `agent/synth-scenes`) — Synthetic test scenes (`crates/scancraft-synth`,
  README there): 30 scenes with an exact truth (plates, vents, grille, screw plate, domes, balls,
  cylinders, saddle, cup, block edges, fine relief, fins, the shell, also on its rim). Scanner
  model checked against S1-S3's `raw_preview.ply` (`examples/synth_realism.rs`: density, normals
  from depth images, correlated noise and hatching, sticker dot / thin or empty ring / halo,
  tables with clutter, pass tilt); `*_marker_holes` = Revo's Fused export. `synth_eval` runs the
  app's pipeline (also `--truth-isolation`), `scripts/overview.py` writes one page per run. Eval
  metric errors fixed (slot-wall "beads", knurl sign, relief base, stray counts, blind pilots,
  hole caps, pass-offset bias). Results and the ranked mesher failures: `docs/open-issues.md`
  §2.5; the app's isolation fails on plates lying on a table with clutter.
- 2026-11-28 (branch `agent/clean-plane`) — Clean stage **Plane Cut** replaces Remove Plane
  (`apps/scancraft/src/plane_cut.rs`): the plane starts on the table (`scancraft_fusion::find_table`,
  lowest flat surface when the largest plane is a plate's top), is moved / tilted / flipped with
  viewport handles, the card or the arrow keys, snaps to a clicked flat spot, tints what it deletes
  red on the GPU (`CutView` in `scancraft-render`), deletes up to a 0.5 mm margin above it, and is
  remembered per pass (`PassMeta.table_cut`, pass frame, saved). Isolate Object then runs on the
  pieces that stood on that table (`segment_on_table`) as a second undo step, Choose Object in the
  toast. Headless check `crates/scancraft-synth/examples/synth_plane_cut.rs`: all 16 checked passes
  keep the part with no clutter (open-issues §2.5 follow-up). GUI not opened yet.
- 2026-11-28 (branch `agent/clean-plane`, review fixes) — `find_table` keeps the up hint's side
  (else the side with more points over the plane), counts points below only under the plane
  unless the plane is curved, and keeps a board or turntable top when something 10 mm tall stands
  on it; after the cut only pieces with points at the cut stand on the table, other fragments
  join within 2 mm (S3: 191 647 -> 333 953 of 335 321). A cut is saved as the pass's table only
  when it is one (not flipped, tilted, moved down or at the grid). The card follows the shown
  passes (table searched again, a placed plane kept), Flip-aware messages, Up/Down keys move the
  plane up/down, arrow at the quad corner nearest the camera, rings labelled with their axis,
  Tilt X/Y from the world axes, Pick Surface stays on after a miss, Choose Object checks what is
  shown before it undoes. `synth_plane_cut --real <ply>`. New `docs/architecture/clean-step.md`
  (Clean tools, Plane Cut rules, ranked audit proposals), open-issues §2.6. Workspace 594 tests.
  GUI still not opened.
- 2026-11-29 (agent pool, overnight; integration branch `agent/night-integration`) — Four
  remote jobs merged, each with its own report in `docs/reports/2026-11-29-*.md`:
  - **Clean step** (`clean-step.md`): P1 "object set by you" (`PassMeta::object_set`, saved with a
    surface fingerprint; `mask_for` keeps the whole pass), P0 one red removal preview for every
    Clean tool (`removal.rs`, `GpuPoint::marked`), P4 Remove Strays per pass (Make Solid's
    `behind_strays` plus a 30° facing guard, app only), P8 Remove Outliers = Merge's 12 / 3 σ,
    Downsample warning, Crop Box drawn with face handles. New `--auto` steps `tool:strays`,
    `strays`, `sor:`, `strayslaser:`, `voxel:`, `cropbox:`, `cropface:`, `resetcleaning`.
  - **Mesh holes** (`mesh-holes.md`): Make Solid projects vertices back onto the data
    (`SolidConfig::project_*`); Reconstruct keeps bore walls (`dense_layers`/`wall_sheet`), 60°
    normal refit, `SurfaceConfig::free_space`. 1.5 mm grille holes 0.52 → 1.40 mm (Reconstruct),
    1.00 → 1.48 mm (Make Solid). **Regression:** new tiny holes along convex edges and rims in
    Reconstruct (open-issues §2.7).
  - **Marker sites** (`marker-sites.md`): `scancraft_mesh::solid::marker_sites` (also cut-outs of
    Revo's Fused export), curved-sheet windows, conic curvature search. Reconstruct sites passing
    53 → 96 of 119. The app still uses the old 3 mm rule.
  - **Alignment** (`align.md`): fine-match conflicts in the score, symmetric alternatives and slide
    search, `RobustAlignment::{alternatives, ambiguity}`, Check Overlap library
    (`overlap.rs`). 2 of 7 flipped two-pass scenes fixed, 3 more flagged; the app shows neither.
  Fix on the way: `--auto` steps with comma arguments. Windows workspace tests 647 passed.
- 2026-11-29 (later; integration branch `agent/day-integration`) — Follow-ups to the overnight jobs,
  two agent-pool jobs plus local checks, each reviewed by a fresh agent and fixed:
  - **App** (`docs/reports/2026-11-29-app-followups.md`): `markers_on_surface` calls
    `scancraft_mesh::solid::marker_sites`; Remove Strays draws its marks 2 mm towards the eye so
    strays behind the surface show (other Clean previews plain); Plane Cut toast laid out on two
    rows and closed by any undo/redo; kit buttons sized to their label; Align card shows
    "Ambiguous", steps through placements ("Placement 2 of 8 · 75 %", `--auto` `altnext`,
    `alt:<n>`), alternatives never "Good", "Found by: Symmetry search". Screenshots checked.
  - **Reconstruct edge holes** (`docs/reports/2026-11-29-mesh-edge-holes.md`):
    `SurfaceConfig::round_convex_edges` (corner = max of the sharp and blended fields) and
    `sparse_faces` (corners between sparse points of one sheet count as known). Boundary loops over
    30 synthetic scenes 747 → 546 (`cbdf027`: 982), widths and Make Solid unchanged; cup rim 82 → 68
    and two-pass shell 120 → 113 miss their targets; thin convex features slightly rounder.
    New `synth_loops` example (loop classification against the truth).
  - **Stray facing guard** on the three real Revo scans: the stored-normal guard (30°) kept 47 % of
    S3's real laser strays (Make Solid genus 11 → 19). Replaced by a guard on the plane of the
    point's own layer (PCA without the sheet in front, 20°, only for sheet-like layers) inside
    `drop_behind_strays`: S3 strays kept 4 %, wrongly flagged surface kept 88 %; the app's own
    guard removed. Measurements outside the repo (`E:\Claude\eval\stray-guard`).

- 2026-11-29/30 — First **server-side chains** on the agent pool (`ap chain start`, files outside the
  repo in `E:\Claude\eval\chains\`): smoke chain, then four chains of build (large) → code review
  (small) [+ measurement re-check (large)] → fix as a followup in the build's sandbox → re-review if
  a high finding. All steps ran and were skipped as their conditions said; every review found real
  problems; the measurement re-check caught wrong opening widths in relief. 8.1 h for all four,
  about a third of it queueing (pool findings sent to the pool's maintainer). Checked locally on
  the real Revo scans and in the app (`E:\Claude\eval\chains-check\`): **relief** (Reconstruct keeps
  fine relief) and **align-all** (ambiguity per pass in Align All) merged; **solid-tilt** (Make Solid
  genus 10 → 22 on the real shell) and **clean-iso** (false "not sure" on S2) stay on their
  branches for fix chains. Details and open points: `docs/open-issues.md` §2.8. Workspace tests on
  all four merged: 703 passed, 0 failed, 22 ignored.
- 2026-11-30 (original PC, branch `agent/align-ui`, local workflow) — Align UI faults from the
  2026-11-30 screen check: an accepted ambiguous / alternative placement (Align All and Align
  Pass) stays a guess (`project.rs::PlacementDoubt`, optional pass field `placement_doubt` with
  the pose it holds for; never Good, amber dot / rows, "Placed by a guess" line, warning status
  lines incl. Refine All), Align All that places nothing keeps its report (Accept disabled with a
  reason, Close), pass rows readable (`kit::item_heading`, `kit::status_row`,
  `kit::row_with_response`), wording. Implemented, reviewed by three lenses with a skeptic per
  finding (12 of 13 fixed), two GUI rounds on synthetic scenes (screenshots outside the repo:
  `E:\Claude\eval\align-ui\shots`). App tests 185 passed. Left open: open-issues 2.8 item 2.
- 2026-11-30 (original PC, branch `agent/testdata`, local workflow) — The user agreed to publish
  the three Revo shell scans as shared test data so pool jobs can run the real-scan checks (only GUI
  checks stay local). GitHub pre-release `testdata-revo-shell-v1` holds one archive (46.5 MB, not in
  git) with S1-S3 `raw_preview.ply`, Revo's markers, the fused clouds, older reference transforms
  and `list.txt` for `SCANCRAFT_ALIGN_DATA`; `tools/testdata/fetch.sh` (manifest
  `testdata/sets.txt`, SHA-256 check, lock, never a half-unpacked set) and `testdata/README.md`
  (what uses the set, exact commands). Fresh fetch + the 4 real_data tests pass (same marker numbers
  as from the original files); script tested in Git Bash and two Linux containers. A published set
  is never replaced; the user may move test data to its own repository later (one URL to change).
- 2026-11-30 (fix chains on the agent pool, checked on the original PC) — Two fix chains (build ->
  code review + measurement re-check -> fix in the build's sandbox -> re-review if high). Every
  step started within 1 min. **clean-iso** merged as one squash commit (its branch history holds
  118 MB of generated scenes committed by mistake): see open-issues 2.8 item 4; on the real scans
  S2's false "not sure" is gone and the masks are unchanged. **solid-tilt** not merged: on the real
  scans its pair checks refuse every correction and lose `main`'s S3 offset shift (genus 10 -> 17);
  next round waits for the pool's DeepSeek integration (open-issues 2.8 item 3). Real-scan checks
  ran locally on the published test set (`revo-shell-v1`).
- 2026-12-01 (agent pool overnight, first chains with DeepSeek flash for build / measurement / fix
  and Claude for reviews; checked on the original PC) — **solid-tilt round 2** merged as one squash
  commit (its branch had merge commits by `agent-pool`): offset-only fallback when the tilt fit is
  refused, so the real scans give the same solid as before (genus 10); the tilt itself is refused on
  the real part (open-issues 2.8 item 3). **eval-speed** merged: `synth_eval --jobs N|auto`
  (1.1-1.3x, the mesher is already parallel), tests that no longer fail under load (unique synth temp
  folders, condition waits, a capture-log race), `tools/eval/run.sh` (quick / full / real),
  `compare.py`, `same_results.py`, baseline once per chain (`tools/eval/README.md`). Chain cost
  shown $2.00 and $1.39 (DeepSeek peak rates) against $10-19 for the Claude-only chains of
  2026-11-30. Local check: tests of mesh / synth / app pass on Windows, `run.sh --quick --real` runs
  in Git Bash (546 s incl. generating the scenes).
- 2026-12-01 (later; release 0.3.0 for the user's test session) — Two pool chains (DeepSeek flash
  build/fix, Claude review, about $1 each): **app-processing** (Make Solid anchors on the reference
  pass; its offset corrections in the status and the Mesh card's Offsets; Merge names passes taken
  whole because isolation was not sure) and **scan-capture** (capture files written once the scan
  worker has ended, saves wait for it, device error ends the capture, Stop while starting stops the
  stream, 13 simulator tests). Local: a GUI pass of the real app found no blockers and six majors,
  fixed in `agent/gui-fixes` (Plane Cut / Isolate on the selected pass when passes are unaligned,
  export format and absolute path, Undo of a mesh, Fill Holes counts, Scan card button, version
  0.3.0, opened projects land on a fitting stage) and on the integration branch (counts at Stop =
  saved = reopened = capture record; Offsets in the Mesh card). Workspace 772 passed. UI cleanup
  list for later: open-issues §3.5.
- 2026-12-01 (afternoon) — Installer for the 0.3.0 test build, after the user's first install: the
  IExpress setup offered no options, the app had no icon and kept a console window open. Now:
  Windows release builds have no console (`windows_subsystem`, the command-line modes attach to
  the parent console), a swappable placeholder icon (`packaging/icons/`, embedded with
  `winresource`, also the window icon), raw recordings of the record shortcut go to
  `%LOCALAPPDATA%\ScanCraft\recordings`, and a classic **Inno Setup** installer
  (`packaging/windows/scancraft.iss`, built by `build_release.ps1`; Inno Setup 6.7.3 on the build
  PC): folder choice, for me / for all users, shortcuts, file types, Apps entry with uninstaller,
  upgrade from the old IExpress install. Silent install / upgrade / file-type / uninstall checks on
  this PC pass.
- 2026-12-02 (agent pool, branch `agent/j-20261202-131026-22b6`) — Three fixes on the integration
  head (`fdff74b`; report `docs/reports/2026-12-02-integration-fixes.md`): Plane Cut no longer takes
  a table-less object's top face as the table, "Close tunnels" skips kept-open sites, the kept-open
  status gives the real reason. Then an independent review found the Plane Cut rule wrong in both
  directions: the kept-side share refused a turntable/board with a small part (14.1 % < 15 %) and
  still accepted an object's face with a bigger bump (24.5 %). Replaced by "at least 25 % of the
  points below the plane lie outside its footprint" (demo block 18 %, refused; plate on a table
  34 %, turntable with desk and wall 44 %, both kept); the surgery's keep-out margin now follows
  the band cell (`docs/reports/2026-12-02-integration-review-fixes.md`). `synth_plane_cut`
  unchanged (16 of 16, S1 291 857 / S2 185 472 / S3 335 152).
- 2026-12-02 (agent pool, branch `agent/j-20261202-154000-8e67`) — Plane Cut safety net on the
  review-fixed integration head (`884b870`): `scancraft_fusion::cut_deletes_its_body` (delete >
  50 % of the shown points and > 60 % of that more than 3 mm below the plane) makes
  `plane_cut.rs::start` treat a flat face as no table and start at the grid with a message; Find
  Table (the user's request) skips the net and places the plane on the face anyway. Measured on
  all 30 synthetic scenes, S1-S3 and the test turntables: the tapered table-less body 83 % / 78 %
  body, every real table pass 0-0.2 % deep. Also pinned the
  small-desk-ring trade-off (a 10-15 mm desk ring round a R 100 turntable is refused; 20 mm and
  5 mm are accepted) with a fusion test and an app test showing the grid start loses only the
  desk's own surface. Review (run 2): points on a surface parallel to the plane (the desk round a
  turntable, a board's table) no longer count as the body, so a turntable with the desk all round
  (60.2 % deep) stays a table (32 % body) and the tapered body is still refused (78 %); wording
  and comments corrected. Report: `docs/reports/2026-12-02-integration-review-fixes.md` §4.
- 2026-12-01/02 (agent pool, branches merged into the integration head; reports
  `docs/reports/2026-12-01-*` and `2026-12-02-*`) — the remaining 2026-12-01/02 chains:
  **ui-round / ui-round-2** (Save As in the close/quit questions, no empty view after a step, a
  history jump frames the geometry, slider values line up, long labels wrap, Save Project as a
  centred modal; app 249 + kit 18), **app-processing** (Make Solid anchors on the reference pass,
  its offset corrections in the Mesh card's Offsets, Merge names whole-taken passes),
  **scan-capture** (a save waits for the scan worker, a device error ends the capture, Stop while
  starting; workspace 747), **table-isolate / table-tilt** (S2's and S3's tilted tables found,
  cut fragments join: S1 291 857 / S2 185 472 / S3 335 152), **hole-select / rim-slits /
  rim-slits-2** (Fill Holes hole picker, Make Solid Keep Open places, Close tunnels: genus
  10 -> 3, off by default, 32-38 s), **solid-holes** (the bracket screw holes are closed by the
  Poisson solve, not the filler; no change committed) and **align-consistency** (Align All no
  longer rejects a correct pose because the unseeded reverse search failed; the placed S1 stays
  1.2-1.9 mm from the marker fit on the trimmed-rim cases). Open points: open-issues §2.9.
- 2026-12-02 (agent pool, branches `agent/j-20261201-202345-d7f6` and
  `agent/j-20261202-183109-8b41`) — **AI features findable
  and explained** (`2026-12-02-ai-entry.md`): the AI Segment card and live-mask section lead to
  Install AI Models…, the installer offers a "Download the AI models (about 380 MB) on first
  start" task with its own marker, and the wording says scans are not uploaded while naming the
  DirectML licence/diagnostics notice. Then the **AI agent tool catalogue** (MCP, design only;
  `docs/architecture/ai-agent-tools.md`, report `2026-12-02-ai-tools.md`): 63 tools in six safety
  classes, one server with headless and bridged fronts; measured use cases fixed 2 of 6
  alignments but broke 2 and worsened 1, the Plane Cut margin keeps 0.3-3.5 points more part on
  37 of 43 synthetic passes but 50 k flat table points on real S2, and did not beat Make Solid's
  default cell. Next steps in the report §7.
- 2026-12-02 (branch `agent/icons`, merged `4ec82c9`) — **laser-scanned-cube icon suite**
  (`packaging/icons/`, generated by `make_icon.py`): app PNG/ICO (window, exe), setup, record and
  simulated-scanner shortcut icons, `.scancraft` / `.scancraftz` file-type icons, master SVGs and
  Linux hicolor/desktop/MIME assets. The Inno Setup installer now uses the setup icon, the
  shortcut and file-type icons and stages them with the zip; the app-bar mark is the new cube
  (`kit::brand_mark`). Checked by building the installer with Inno Setup 6 and a 1600x1000 app-bar
  screenshot.
- 2026-12-02 (agent pool, branch `agent/usb-plan`, merged `cb7d7af`) — **POP 4 over USB, phases
  0-2** (`docs/architecture/usb-transport.md`, captures
  `docs/protocol/captures/2026-12-01-usb-{probe,streams}.md`): over Windows' own drivers the
  UVC extension unit runs the scanner's own `zx_cmd.cgi` (control), the selector-1/2 file channel
  reads the calibration, and Full-field HD gives depth at 12.4-12.7 fps (Wi-Fi 6.5) with 0.19 mm
  cylinder RMS on a can. The driver is split behind control/media transport traits with Wi-Fi
  behaviour unchanged; the platform-independent USB link (shell, CGI control transport, unframed
  UVC frame decode, a fake extension unit) is `crates/scancraft-driver-revopoint/src/usb/`, 58
  driver tests pass on Windows. Open: phase 3 (Media Foundation / KS binding and USB discovery),
  USB colour, Hybrid 640x2560, a flat-target check, the scanner `/tmp` cleanup for long commands.
- 2026-12-03 (agent pool, branch `agent/j-20261202-183114-96d2`) — **evaluation coverage**
  (`docs/reports/2026-12-03-eval-coverage.md`): two Plane Cut join scenes (`cut_join_shell`,
  `cut_join_table`; `synth_plane_cut` 16 -> 18 passes) and Align All direction-check scenes plus
  the trimmed-rim real-data test (`real_data_trim`), so the fragment join and the seeded
  reverse-ICP path are visible in the chain's numbers. `tools/eval/run.sh --real-align` runs the
  four `real_data` tests and `real_data_trim`.
- 2026-12-03 (agent pool, branch `agent/j-20261202-183103-16b0`) — **scanner bring-up manual,
  conformance kit and template driver** (`docs/guides/adding-a-scanner.md`,
  `scanner-bringup-checklist.md`; report `2026-12-03-scanner-guide.md`): vendor export vs driver,
  the driver contract, phases with exit criteria, a safety sign-off, legal notes and a starter
  prompt; `examples/conformance.rs` checks a driver (`--gentle` / `--skip-check` / `--ports` /
  USB interface+endpoint) and was validated with a broken fake per check; the template crate
  shows the contract. Limits: the kit cannot judge geometry, and the template's recording format
  has no decoder in the app yet. Workspace 925 passed, 0 failed, 22 ignored.
- 2026-12-03 (agent pool, branch `agent/j-20261202-183058-9131`) — **UI round 3**
  (`docs/reports/2026-12-03-ui-round-3.md`): Fill Holes size labels no longer overlap (measured
  placement, pointer's hole first), the status bar wraps a long message and the export path gets
  a full-path tooltip (measured with the edit's real font), Setup can close a running ScanCraft
  (`WM_QUERYENDSESSION`; a refused close wakes the loop; quit-without-saving stops a running
  capture normally), and the load-flaky replay test was diagnosed as reloaded keyframes without
  their free-space view (probable, not proven; 10 loaded runs pass). Workspace 910 passed.
- 2026-12-03 (chain docs-refresh, branch `agent/j-20261202-225250-4c4e`) — **status documents
  refreshed**: open-issues' done items marked and shortened with a dated "State on 2026-12-03"
  top list, recent report open points added (§2.9, §4.3-4.5), HANDOFF §1 and §5-6 brought to USB
  phases 0-2 / installer / icons / tunnels / AI / scanner guide, and the new documents added to
  the map. Report: `docs/reports/2026-12-03-docs-refresh.md`.
- 2026-12-03 (chain solid-surgery, branch `agent/j-20261203-101748-b085`) — **Make Solid's tunnel
  surgery is local and on by default** (default reversed the same evening, see the next entry): genus 10 -> 4 on the Revo shell in 5-7 s (was 32-38 s),
  caps are the hole filler's Liepa triangulation checked against the surface, and the 0.30
  measured-share guard keeps one-sided through-holes open (`perforated_grille_same_side` 139; the
  0.35 first version closed one). Review fixes: a boundary loop over `DP_MAX_EDGES` (200) refuses
  the cut instead of running the O(n^3) programme, a test pins the 0.30 default, the synthetic
  eval runs the surgery by default (`SCANCRAFT_SOLID_SURGERY=0` opts out), and the "fold-free"
  claim is corrected: a cap can fold on a ragged non-planar loop and the finish stage relaxes it
  (refusing folded caps loses four of the five tunnels). Report:
  `docs/reports/2026-12-03-solid-surgery.md`.
- 2026-12-03 (evening; integration branch `agent/integ-1203c`, chains on Sonnet) — Merged
  **align-rim-slide** (a pass that slid along a trimmed rim is re-fitted and flagged weakly held,
  never Good; one rule `refit_weak_placements` shared by the app and the real-data harness),
  **ui-round-4** (Source/Object rows, Reset Cleaning only when there is something to reset, the
  "Both ways" check saved; a whole-pass object choice belongs to the points it was judged on),
  **live-ai-mask** (Scan stage: fusion waits until the object is locked, a lost mask still moves
  the tracker without fusing, a mask left on can always be turned off; squashed because of
  `agent-pool` authored commits) and the solid-surgery verification fixes (whole-mesh genus after
  every kept cut, refused caps counted, a one-sided through-hole sweep). Each chain was checked by
  an independent verification pass and the findings fixed. **User decision:** Make Solid's "Close
  tunnels" is **off by default** — the sweep shows it closes real holes scanned from one side on 5
  of 12 plate variants and nothing separates them from invented tunnels; automatic functions must
  leave the user the choice. The synthetic eval follows (`SCANCRAFT_SOLID_SURGERY=1` turns it
  on). Reports: `docs/reports/2026-12-03-{solid-surgery,align-rim-slide,ui-round-4,live-ai-mask}.md`.
- 2026-12-03 (laptop with the scanner, branch `agent/usb-phase3`) — **POP 4 over USB, phase 3**
  (`src/usb/windows.rs`, `docs/protocol/captures/2026-12-03-usb-phase3.md`): discovery lists the
  scanner over USB, `connect` opens it on Windows' own drivers (Media Foundation + KS extension
  unit), and Full-field HD with Feature or Marker tracking runs through `mode_check` (12.6 fps,
  0 lost; preview then scan on one connection; a USB recording replays offline). Each stream
  opens its own media source: a second reader on a used source delivered nothing. A waiting read
  at the stop is ended with `IMFMediaSource::Stop`, because `Shutdown` alone did not end it. A
  helper script on the device makes each control query ~120 ms instead of ~470 ms, which brings
  the first frame from 13.3 s to 6.1 s. Colour and the other light sources are refused over USB;
  in the app (scripted run) Find Scanners lists the USB scanner, preview, scan, save and replay
  work; USB frames now read the in-band frame counter, so a pass replays exactly (33 frames,
  0.000 mm).
- 2026-12-04 (agent pool, docs only) — **Status documents refreshed** after the 2026-12-03
  merges: open-issues "State on 2026-12-04" (live AI mask gating merged, real SAM 2.1 / GPU /
  scanner run and mask recording open; USB phase 3 merged with the review's 3 medium and 9 low
  findings open, the two low ones about the docs done here; mesh edit tools §4.7 planned, not
  started), USB status made consistent (a scripted app run over USB worked; plug/unplug and a
  moving-scanner scan are open), HANDOFF §3 gives the USB recovery (power cycle after Disconnect
  has had time to finish; Wi-Fi restart if on Wi-Fi; a USB restart is still open), document map
  extended, dev build as a pool script step in `packaging/cross/README.md`. Report: `docs/reports/2026-12-04-docs-refresh.md`.
- 2026-12-06 — Kabsch: every caller on the exact solver (old `svd_3x3` deleted); the switch alone
  moved real S1->S3 to 1.58 mm from the marker fit because `align_global` refined only the best of
  two nearly tied coarse starts; it now refines every start >= 0.5 of the best (max 3). Real-data
  tests pass with unchanged limits, `real_data_trim` accepts BothDirections (open-issues §4.3).
  Merged into `dev`: `agent/usb-laser`, `agent/kabsch-exact`, the missing align-investigation
  report. Worktrees and build caches removed. New `docs/STATUS.md`: done / open for planning.
- 2026-12-06 (branch `agent/wifi-modes`) — **Scanner Wi-Fi in ScanCraft.** Live switch of the POP 4
  to its own access point and back over USB worked (the user scanned over the scanner's network);
  `sync; reboot` over the USB shell restarts the scanner. New vendor-neutral driver API
  (`scancraft_driver::network`: `network_settings`, `change_network_settings`, `restart`,
  `Secret`), POP 4 implementation `scancraft-driver-revopoint/src/wifi.rs` (files staged as
  numbered `printf` pieces, joined, read back, then moved by one script), Connect stage section
  Scanner Wi-Fi (own network + password, join a network + password, Apply, Restart Scanner;
  `--auto` step `wifi`). Found: a raw `=` in a `system_cmd` query makes the CGI drop the command,
  and commands run out of order (device-internals §1). Checked: write path self-test over USB
  (`examples/wifi_settings.rs selftest`), form screenshot with the real scanner; Apply from the
  window and a restart into the new mode not yet tried. `docs/protocol/wifi-modes.md` §3.
- 2026-12-06 (branch `agent/ui-residues`) — **Flaky tests, exact pass reopen, UI residues.** Fixed
  `dead_pid()` PID reuse flakes (`NEVER_A_PID`, `process_started_ms = Some(1)`, `liveness_from`
  `Unknown`, 20/20 under load); made reopened passes match live (`FreeSpaceView` quantised to `u16`
  in `pass-<id>/views.bin`, registration sample + adapted `coarse_voxels` persisted, quantised live
  fusion, `ObjectMask` v4 `kf_key` nearest-neighbour label transfer + `cached_matching` `Object`
  row check, strict `< 0.05 mm` + `reloaded_fused == live_fused` 20/20 under load, `eval` 0 of
  2,562 numbers changed); fixed Plane Cut `Deletes` `status_row`, renamed duplicate `"Captured
  with"` row to `"Software"`, and expanded long tabs into free strip room (`ui_shell.rs`); verified
  all §3.5 UI items in Windows `--auto` screenshots (`revo-shell-v1`) and measured Radeon 890M GPU
  frame time (`Remove Outliers` 17.68 ms/f at 683k pts). Report:
  `docs/reports/2026-12-06-ui-residues-flaky.md`.
- 2026-12-06 / 2026-12-07 (branch `agent/ai-live-mask`) — **Live AI masking, `ai-models-sam21-v1` download & post-scan AI Segment on real GPU.**
  Tested on `AMD Radeon(TM) 890M Graphics` DirectML (`docs/reports/2026-12-06-ai-live-mask.md`):
  pinned GitHub pre-release `ai-models-sam21-v1` `.tar.gz` archives (`manifest.rs::ReleaseArchive`),
  wired GitHub-first atomic same-volume staging + size/SHA-256 verification (default `1024 + mem2-fp16 + mem2-fp32`
  + ORT/DirectML `"about 600 MB"`, Hugging Face fallback for `1024 px`, optional `mem4` on request in modal,
  updated `scancraft.iss`), added `hash-cache.json` + `selection-cache.json` (`inspect_pack` `2.4 ms`, warm loads `~2.5–2.8 s`),
  background warm-up, modal selector + `Re-run Benchmark`. Fixed Turntable `NoDepth` bug, added
  `pose_history` orbit warp + `mask_depth` Z-buffer occlusion check + separable age erosion +
  `MAX_MASK_LAG_MS = 800 ms` + `mem2` prompt preservation + skip `memory_encoder` on unstored frames
  (`1024-fp32` `0.0%` leak on all 7 simulator scenarios; `512-mem2-fp16` `110–121 ms/f`, `0.0%` leak
  on Vase orbit/turntable), click-to-frame mapping, auto-Colour inset switch, and HUD latency rows.
  Added optional `pass-<id>/live_mask.bin` (`SCLMASK\0` v1) with deterministic `--replay-pass`.
  Post-scan `Tool::AiSegment`: async JPEG decode (`4.9 ms`), 32-entry FIFO `VisionFeatures` cache
  (`92.7 ms` 1024 / `35.0 ms` 512 warm clicks), click queueing while busy, live-mask seeding,
  `512`/`1024` toggle (`2.6 s` Propagate All, `99.91%` 3D agreement), Cancel + progress. Verified
  with `--auto` screenshots and full workspace tests.
- 2026-12-09 (branch `agent/global-markers`, simulator only) — **Global Marker two-step workflow**
  (`docs/reports/2026-12-09-global-marker-workflow.md`): Capture Marker Map (markers only,
  refined over every observation, saved in `%LOCALAPPDATA%\ScanCraft\marker-maps`), Import Revo
  Markers… (`marker_framework.mkf`), Track against a chosen map (`GlobalMarkerStep::Track`, the
  model starts only on a fixed marker pose); later passes on the same map are placed as "Marker
  map" without Align; the pass keeps `pass-<id>/marker_map.json`. `refine_map` leaves out
  observations millimetres off (map 0.57 → 0.06 mm RMS against the simulator's stickers). App
  test: two passes 0.34° / 1.13 mm and 0.21° / 0.91 mm worst against the simulator truth.
- 2026-12-09 — **Integration into `dev`:** the laser-plane fix (Cross Lines + Marker calibrates its
  planes from marker-verified pairings, `docs/reports/2026-12-08-laser-planes-usb.md`),
  `agent/night-1207` with the four 2026-12-08 review-fix jobs (live AI mask with split fusion, AI
  engine, lock/tabs, laser reference-plane check off by default) and `agent/global-markers`
  (record a marker map, track later passes against it, Revo import). Conflicts kept both sides;
  a review of the resolutions found three interaction bugs, fixed: a marker map capture ignores the
  live AI mask (test), a marker check that drops stored planes marks them online, and
  `laser_cross_classify CALIBRATE_TO` calibrates like the app. Workspace tests pass (app 491); the
  scraper replay is unchanged (median 0.21 mm from Revo's cloud). Live scanner checks still open.
- 2026-12-10 (agent pool, branch `agent/j-20261210-153546-9e81`) — **Compressed raw recordings**
  (`scan-sessions.md` §8): a USB laser scan at 104 fps wrote ~280 MB/s and a laptop SSD dropped 92
  records. `RawRecorder` now compresses each record with zstd level 1 on 2-4 worker threads (only
  when smaller; order kept) into a chunked file (8-byte header, 10-byte chunk headers); readers
  (`recording::{open_span, open_file, read_file}`, `container::RecordReader`, `decode_recording*`,
  the replay) take old plain files too, appending keeps a file's form, new optional counters
  `bytes_in`, `records_compressed`, `compression_ratio`, `container` in capture.json. Synthetic laser
  frames: ratio 2.5-5, 2 threads >= 580 MB/s in. Real sensor ratio and an MSVC build not checked.
- 2026-12-11 (branch `agent/ff-marker`) — **Full-field HD + Marker quality** (user: "very bad"
  against a laser pass of the same scene; `docs/reports/2026-12-11-ff-marker-quality.md`). Depth
  is ~16 ms later than the IR pair whose marker pose places it: over USB each frame now waits for
  the next marker pose and is fused at the interpolated pose (`scancraft-pipeline/src/depth_timing.rs`),
  frames whose surface moves above 200 mm/s (sliding or turning) are not fused and the state says
  Slow above 80 mm/s. Marker-placed dense
  depth fuses by `scancraft_slam::DenseMarkerFusion` (merge along the normal, 3 observations,
  1 mm carve, conflict gate). Replay of the private recordings: median to the laser surface
  0.915 -> 0.324 mm, within 0.5 mm 31 -> 63 %, patch std 0.365/0.335 -> 0.256/0.208 mm (target 0.18 needs the
  pose refinement, kept off); laser, Feature and VCSEL replays unchanged. Review fixes (report §7):
  speed gates by surface speed, pass flag `dense_marker_fusion` (0.3.0 passes keep their fusion),
  waiting frame fused at Pause, late keyframes on their own tracking.csv rows.
- 2026-12-12 (branch `agent/qlz-replace`) — **QuickLZ decoder replaced for licence reasons.** The old
  `crates/scancraft-driver-revopoint/src/quicklz.rs` turned out to be a close translation of the
  GPL QuickLZ 1.5.0 C decoder, which cannot stay in this MIT/Apache project. It is superseded by a
  slice-based level-1 decoder derived from the MIT/Apache `quicklz` crate 0.3.1 (ReSpeak/quicklz,
  Flakebi; `apps/scancraft/ATTRIBUTION.md`), same public API; the old file stays in git history
  only (`d742048`, `783bcf2`). The crate is now a dev-dependency (reference coder for the tests).
  Stored blocks are accepted whatever their level bits (USB recorder flags `0x02`), compressed
  level 3 is refused, corrupt or truncated blocks return an error. New tests: differential against
  the crate (every length 0-1999 plus 4 KiB, 64 KiB and 700 KiB in five data flavours, also every
  prefix), stored `0x02`, level 3, every truncation, random byte flips. Depth frame
  (`tests/fixtures/pop4_depth_frame.bin`, 655 360 B out, `bench_depth_frame`): 1.5-2.0 ms per frame
  depending on machine load (old decoder 1.8 ms, crate 2.7-3.6 ms in the same runs); prefix of
  128 B 0.3 µs. `docs/protocol/framing.md` §5.1 corrected (short header: one byte per size).
  Review fixes: the two recorded POP 4 frames (the scanner's own encoder) are now checked byte for
  byte against the crate and a pinned SHA-256; compressed blocks with streaming-buffer bits (flags
  bits 4-5) are refused; `copy_buffer_bytes` checked against a byte loop for distances 1-20; the
  "Stream Mode" claim in framing.md / developer_handoff.md corrected (each packet is a
  self-contained block). Tests: `cargo test --release -p scancraft-driver-revopoint --lib -- --skip
  discovery`, **and the quicklz tests also without `--release`**
  (`cargo test -p scancraft-driver-revopoint --lib quicklz`; only there do overflows panic).
  Published builds up to 0.3.0 contain the old decoder: the user decides what to do with them
  (`docs/open-issues.md` 4.13).
- 2026-12-12 (branch `agent/turntable-markers`) — **Turntable passes with markers on the
  turntable and on the table** (`docs/reports/2026-12-12-turntable-markers.md`). The marker tracker
  built one map, so table stickers mixed in: laser modes stuck (176° off), a Global Marker map
  captured on the turntable held 1 turntable + 11 table markers, 16° steps stuck. Now turntable
  Marker / Global Marker passes split the markers (`scancraft-markers/src/split.rs`): a static
  scene map fitted first, geometry seeds (depth region or two marker layers, judged in the
  object's world), motion over a long baseline decides, a two-set guard; the depth crop follows
  the table markers once a held scanner moved; `markers_only` runs the region stage;
  `StoredMarkerMap::doubtful`. Simulator: every turntable marker case 0.22-0.49° / 1.4-3.3 mm with
  13 or 26 table stickers, map 15+1; handheld numbers unchanged (it only warns about two groups).
  App: table markers as blue squares, four pills. No scanner used; live plan in the report §6.
  Review fixes (report §7):
  - a depth region replaces a region taken from marker layers and sends layer-seeded "table"
    markers on the turntable top back to the object (box-top stickers); still a limit in laser
    modes;
  - the first map takes rim markers (or after 12 frames all but the table's) instead of waiting
    for good;
  - a weak turntable group (4-5 markers, same markers 5 checks in a row) takes the pose back;
  - the scene pose is applied however small, with no scene growth or votes while it is stale and
    a global re-locate for a moved scanner (held-13-s8 table 5.8 → 0.0 %);
  - the two-set search is skipped on stored maps and bounded for the handheld hint (was up to
    50 ms).
- 2026-12-12 (agent/codex-feedback-1212) — Marker laser crops follow the part and check the
  support plane against stationary markers. Slow weak groups use angular travel. Restored RGB
  on pass rebuild, separated Browser width, added Rename Pass and startup discovery. Offline
  replay, tests and remaining live checks in docs/reports/2026-12-12-codex-feedback.md.
- 2026-12-12 (agent/codex-feedback-1212) — Auto motion defaults on marker modes. Repeated
  two-group evidence rolls back the current capture and switches to Turntable. Saved switch
  timing, simulator tests and six offline replays documented in the feedback report above.

- 2026-12-12 (agent/codex-feedback-1212) Reviewed continued colour capture, Auto Stop and Continue,
  marker map pruning and laser crops. See docs/reports/2026-12-12-codex-feedback.md for both
  six-pass replays, outstanding low findings and live scanner checks.
- 2026-12-13 (agent/codex-feedback-1212) Second review covers raised platters, centring after
  a delayed fix and retaining requested motion on new passes. See the round 2 section of
  docs/reports/2026-12-12-codex-feedback.md for the 125 mm platter measurements.
- 2026-12-15 (agent pool, branch `agent/j-20261215-205250-306a`) — **Align the two faces of a thin
  wall that share no surface** (`docs/reports/2026-12-15-thin-wall-align.md`): `align_robust` tries
  the source moved inwards by the wall thickness (`scancraft-align/src/thin_wall.rs`) when the
  ordinary search is not Good, consistent and covering; the result is marked through the wall with
  its thickness. Synthetic V fold / dome sheets (2, 3.7, 6 mm) within 0.1 deg / 0.35 mm; the real
  Revo S2 -> S1 (Poor before) is placed through a 2.84 mm wall; shell synth scenes 2 of 15 passes
  fixed; real-data and synth results otherwise unchanged. Align All prefers overlaps and makes
  through-wall edges close loops within 1 deg / 0.5 mm. App: "Placed as the other side of a X mm
  wall", weak ones a guess. Owner's own passes not tried. Tool ideas in open-issues §4.14.
- 2026-12-16 (agent pool, branch `agent/j-20261215-205250-306a`, review fixes) — Review of the thin-wall
  alignment fixed (report §7): the wall path also runs when the ordinary search finds nothing, poses
  that agree are refined once, Align All searches for walls only between groups of passes the
  settled edges leave apart, loops through a wall tree edge use the tight limits, a weak wall's
  doubt is inherited by the passes below it, a pass at its rival is not saved as placed through a wall.
- 2026-12-16 (agent pool, branch `agent/j-20261215-205250-306a`, second review round) — Thin-wall
  search only on a sign of a wall (`thin_wall::wanted`: no Good + consistent result, or both passes
  sheet-like, or a candidate pairing them as two faces): a Good partial overlap of an ordinary part no
  longer pays for it (dense case 11 s -> 7 s). `align_robust` split into `align_ordinary` /
  `align_walls`; Align All reuses its first-phase results, searches at most 4 pairs per group pair, 2 in
  parallel. Loop rejection blames the wall edge; Align All card uses `shown_wall()`; inherited weak
  walls worded as "hangs on". Wall band 0.8-8 mm changes 0 of 476 ordinary qualities. Two tests made
  to fail on the old code. Timings and numbers: report §8.
- 2026-12-22 — **Merged into `dev`:** the tracking review fixes (`agent/tracking-review`), the live
  preview / capture view fixes, near hold and turntable turn limit (`agent/tracking-appfix`), and colour
  + geometry tracking stage 1, off by default. Stage 1 was checked on ten live turntable passes against
  the platter angle measured from the marker dots in the colour pictures
  (`docs/reports/2026-12-21-colour-geometry-s1.md` §13). Found on the way: Hybrid HD's stereo match runs
  inside the serial tracking step (73 ms of 88-115 ms per frame in the replay) because host-stereo
  sources have no frame-pool preparer; `agent/live-speed` works on it.
- 2026-12-22 (later) — **Merged into `dev`:** three pieces with their review fixes.
  - **Live speed** (`docs/reports/2026-12-22-live-speed.md`): Hybrid HD and VCSEL stereo run in the frame
    pool, and merging a keyframe costs about a fifth, so the queue after Stop is gone in a simulation of
    the recorded passes. On a quiet PC the recorded worker used 237-240 of 240 frames on five Color
    recordings (before: 169-195). Tracking results are identical. No live scanner test.
  - **Tracking benchmark** (`tools/eval/track.sh`, guide `tools/eval/TRACKING.md`): 39 simulated passes
    over all tracking modes against exact truth. Run it before and after a tracking change. It shows that
    Feature and Color often accept a wrong pose right after missing frames, and that on noise seed 5
    the turntable filter takes the still table for the turntable (fix in progress).
  - **Stored marker map**: the turntable's working volume waits for the first pose on the map. When the
    scanner stood elsewhere than at the map capture it was set up at a guessed place and cut the part
    (benchmark case `global-true-table-normal`, seed 1: coverage 22 -> 100 %).
- 2026-12-24 (branch `agent/tracking-recovery-3`, not merged) — **Feature finds its place again
  after a loss** (`docs/reports/2026-12-24-recover-after-loss-3.md`): a return needs a second
  agreeing frame, must explain the points off the largest plane (handheld) and may not be more than
  75° from the platter's turn (turntable). Private handheld passes 152 -> 0 wrong frames, turntable
  steps after a gap 21 -> 51 of 60 right; on unseen passes two of four targets missed (lost and
  far-off frames). Color, Marker and laser unchanged. No scanner used.
- 2026-12-25 (branch `agent/tracking-recovery-3`, not merged) — **Review fixes of Feature's return after a loss** (report
  `2026-12-24-recover-after-loss-3.md`, section Review). Flat parts with a low relief, small things added or taken away, a stopped platter,
  Continue Pass on like sides and slow frames no longer lock a pass out or turn it by half. Three rules of the first
  fix version were worse by hand (one return 58° off, a simulated part half a turn off, one unseen pass 12° off) and are cut back or gone.
  Unseen handheld passes: long returns 34 right / 3 wrong (`dev` 10 / 19). Lesson: run the simulator *and* new gap places
  after every fix, a return rule that helps on the platter can harm by hand. No scanner used.
- 2026-12-23 (agent pool, branch `agent/j-20261222-212552-1ed5`) — **Track Again and Recover**
  (`docs/reports/2026-12-23-track-again.md`, scan-sessions.md §8): a recorded pass is computed again from
  all recorded frames with today's rules and offered beside the old one (Replace, Keep Both, Reject). A
  frame link puts it where the old pass is, or there is none and only Keep Both. Crash recordings become
  passes the same way. Simulator: 0.16 mm worst pose error where a live scan with gaps had 6 mm. The three
  real USB recordings recover; VCSEL came out worse than live. No real Full-field recording was tried.
  Review fixes (2026-12-24) in the report; on a turntable pass more frames gave 0.18 mm more pose error.
- 2026-12-24 (agent pool, branch `agent/j-20261223-153647-621b`) — **Audit findings in the app fixed**
  (`docs/reports/2026-12-23-audit-fix-app.md`; tests in `audit_tests.rs`, `audit_texts_tests.rs`). Part 1: no save, close
  or undo loses a pass, a recording or notes; unreadable files are kept and named; results go when their passes change
  (`invalidate_results`). Part 2 (user audit 4-14): Make Solid names its passes; the depth window follows an untouched
  mode (**VCSEL Rapid now starts at 200-600 mm**, no other setting changed) and Same Settings the pass; the laser modes
  show their fixed 150-450 mm; hints follow the running pass (`app_hints.rs`). Kit buttons never show
  `on_disabled_hover_text`: use `ui_panels::grey_because`. Not looked at in a window. Review: seven findings fixed (a file held open takes the whole
  save back, unread results follow their passes; report, "Review").
- 2026-12-24 (agent pool, branch `agent/j-20261223-153652-410f`) — **Scanner start, stop and close**
  (`docs/reports/2026-12-23-audit-fix-device.md`): closing waits for a running start and its stop (at most
  60 s), a stop the scanner did not confirm is said and stays owed, a crashed program's lock is taken over,
  Windows does not sleep while a stream runs. Requests of normal starts and stops unchanged. Proven on a
  fake scanner only; what the real one must show is in the report, section 5.
- 2026-12-24 (branch `agent/mesh-own-review`, one squash commit) — **Meshing at ScanCraft's own scan noise**
  (`docs/reports/2026-12-22-mesh-own-scan-noise.md`, `2026-12-23-mesh-own-recordings.md`; its section 9 holds
  where they differ). Merge's outlier filter keeps sparse faces, Reconstruct and Make Solid follow the
  scan's noise, Reconstruct's radius grows to at most 2.1 times the set one, no pits down to laser strays.
  New scenes `own_*` in `scancraft-synth`. Open: open-issues §2.11 (loose sheets of strays now stay in Merge;
  Remove Outliers still has the plain limit).
- 2026-12-24 (branch `agent/integ-1224`) — **Track Again, the audit fixes and the new isolation put
  together**, with tests of what they do to each other (`apps/scancraft/src/combined_tests.rs`). Faults of
  the combination, fixed: an undone Recover counted as a deleted pass (recording not offered again, left out
  of a bundle); Track Again ran on a pass with an unread part; Replace deleted results of other passes; a
  quit during a recovery deleted the recordings (the app goes on working while its window waits for the
  scanner); a setting of a later version stood in for the one the run used; Near and Far on the card of a
  laser pass. State without the isolation: `26700979`.
- 2026-12-24 (branch `agent/wall-thickness`) — **Alignment through a thin wall says how sure the thickness is**
  (`docs/reports/2026-12-24-wall-thickness.md`): on a gently bent sheet thickness and place are nearly
  interchangeable, and Align called one of them Good (1.0 to 4.6 mm on a private part with a 3.0 mm wall). Now
  `ThroughWall::range_mm` holds what the scans allow (`scancraft-align/src/wall_thickness.rs`), an open range is a
  guess in Align Pass, Align All and for passes that hang on it, both directions and all pairs across a wall share
  one thickness, and "Wall thickness" + Place Again on the Align card takes a measured one (saved as optional
  `given_mm` / `range_mm`; `--auto` step `wallthickness:<mm>`). Ordinary placements are byte-identical on the Revo
  sets. Not looked at in the window.
- 2026-12-24 (branch `agent/wall-thickness`, review fixes) — Review of the wall thickness, nine findings fixed or told
  (report §9): a typed thickness no longer stretches the range the scans allow (Align All called an excluded one
  Good), walls from older projects open as a guess, fits by hand and Point Pairs read the wall and keep the given
  thickness (`HandFitConfig::known_mm`, `settle_on_wall`), Align Pass onto a guessed wall is a guess too
  (`AlignCheck::on_guess`), and the card tells how far the pass may lie along the wall
  (`ThroughWall::sideways_mm`). Open: thinner flanks of formed parts, wall search on a dome depends on the frame.
- 2026-12-24 (agent pool, branch `agent/j-20261224-135444-eb86`) — **Track Again second-review fixes**
  (TA-1..TA-7 + second-reader findings; report `docs/reports/2026-12-23-track-again.md` "Second review"):
  masks, gates and histories looked up by device time, not by a counted frame number (TA-1, high: live
  frame numbers and replay packet counts differ by 17-87 on real recordings); the old tracker counted in
  the undo history's memory (TA-2); a waiting result asked about before closing a tab or the program
  (TA-5); a changed Near/Far applied per session, only the moved limit (TA-6); a second run's card says
  it starts from the recording's settings (TA-7); the Pass finished strip shows one run's numbers after
  Replace (SR-1); a refusal no longer points to a deleted source pass (SR-2). TA-3/TA-4 were already fixed
  on the joint branch. Each fix has a test that fails without it.
- 2026-12-24 (branch `agent/integ-1224`) — **The new automatic isolation (`agent/isolate-int`) is out of the joint
  branch again**: with it, Align All places one scan of `revo-scraper-v1` turned over (179.3 deg) and calls it Good
  (`real_data_scraper`, `align_all_with_each_reference`); without it nothing is placed there. The plate-clutter fix
  (`agent/j-20261224-142657-5cd1`) repairs the pairs, not Align All. To bring it back: revert the revert of `4a4126a0`,
  merge that fix, and find why Align All takes the turned-over edge.
- 2026-12-24 (agent pool, branch `agent/j-20261224-135448-dd10`) — **Third-review save/open findings
  fixed** (SAVE-1…8 plus the second reader's two): imports and added passes never take a pass folder on
  disk (`free_pass_id`), a folder tab's Save As writes the project even when the old raw recordings
  cannot be copied (message names them), a recovered bundle's save copies never-saved pass folders
  whole, `rename_replace` waits on Windows errors 32/33, a failed save to a proposed name can be retried,
  `source_moved` reaches parked tabs, an unread merged model keeps its cleaned mark, Clear All names the
  unread passes it keeps, a late capture-record failure is a note not a failed save, and a save names
  kept files not brought along. Report: `docs/reports/2026-12-23-audit-fix-app.md` "Third review".
  App 864 passed, scancraft-io 86, Linux only.
- 2026-12-24 (agent pool, branch `agent/j-20261224-120333-dc47`, run 6) — **Window-close review
  fixed** (`217f9b5`, report §7): the scanner tests' window now runs as eframe 0.36.2 does
  (logic then ui in one pass when visible, logic only when minimised, events cleared after each
  pass, CancelClose honoured), which showed four faults the hand-set close requests hid: one
  click on the idle app did nothing and left it shut down (the next close dropped unsaved passes
  without asking), a minimised window's close was lost (only restored, no question), a quit after
  a failed disconnect skipped the 'Check the Scanner' question, and a minimised app did not end
  for an installer or a quit under way. Fixed in `logic`/`begin_quit`/`ui`; 8 new tests, each
  failing without its fix (rule off: 12 of 21 scanner tests fail). App suite 726 passed. No
  scanner, no Windows here.
- 2026-12-24 (agent pool, branch `agent/j-20261224-120333-dc47`) — **Second review of the
  start/stop/close fixes** (`docs/reports/2026-12-23-audit-fix-device.md` §6): the alert on every
  stage and for a preview's stop, an unconfirmed stop belongs to its scanner, minimised-window
  close and sleep holds, event-based sequence tests, the colour-stage cancel, the start-cancel
  flag taken by every start, owed stops and failed closes returned as errors, the USB restart
  lock, the connect's one more stop, a test for the disconnect wait, and the live-check list
  rewritten. No scanner here; section 5 lists the live checks.
- 2026-12-24 (agent pool, branch `agent/j-20261224-120333-dc47`, runs 8-10) — **Warnings review
  fixed** (`docs/reports/2026-12-23-audit-fix-device.md` §8): live check 2 no longer runs beside
  another program's capture; the driver's unconfirmed stops are keyed by serial, not address; a
  stop warning belongs to its scanner (the "Disconnect" advice only for the connected one, another
  scanner's open stop holds nothing back); a disconnect whose own stop got through replaces the
  warning in the status line; a USB restart whose reboot write is refused is an error; the driver
  tests need no `sleep`; the light alert ends with a "Scanner Is Off" action and hides no progress
  pill. No scanner, no Windows here.
- 2026-12-24 (agent pool, branch `agent/j-20261224-083524-e6e9`) — **Marker map capture fixes**
  (`docs/reports/2026-12-24-marker-map-doubles.md`): `global.rs::join_doubles` joins doubled
  stickers by a trial refinement before `refine_map` (never entries seen together in one frame);
  `tracker.rs::repair_contradicted` re-places an entry that 3 frames contradict while the others
  agree (map captures only; normal-speed lost frames 50 -> 22 of 207 total, fast-speed cause
  diagnosed but open); `library.rs::rename_in` renames a stored map (id stays, atomic, no
  overwrite; not wired into the app). Simulator only; an orbit-case map-error regression of the
  repair is documented in the report.
- 2026-12-24 (same branch, step E) — **Marker map repair regression root-caused and fixed**
  (report updated): old observations of a re-placed entry stayed in the recorded frames and
  pulled the final refinement back (round 0 has no outlier rejection). Fixes: the repair drops
  the entry's old observations on re-placement (`61b0a03d`), and `global.rs::prune_weak_entries`
  leaves entries with <5 kept observations or median residual >3x the map median out of the
  stored map (`2e3ba22c`). All 40 measured cases (main + orbit, seeds 1-8) within target:
  worst within dev + 0.02 mm, no entry >1 mm off, lost not above dev. Fast-speed lost-frame
  cause diagnosed with numbers (young map, 3-5 inliers < reloc_min_inliers = 6, bootstrap
  chicken-and-egg), not fixed.
- 2026-12-24 (same branch, review steps 1-5) — An independent review of the marker map work
  (commit `9edf1d98`, two reviewers + a second reader) found 11 code findings and 1 measuring
  finding; each settled in its own run, test first, details in
  `docs/reports/2026-12-24-marker-map-doubles.md` ("Review" part). Step 1: the id is the file
  name again (settles map-code-3/4/8/11 together). Step 2: the repair is gated off in turntable
  passes, limited to young entries (<20 observations, never seeded) and has its own
  `repair_map` switch set only for the map capture (map-code-1/7/10). Step 3: `join_doubles`
  candidates carry marker ids not list positions (panic fix, map-code-2), `rms_before`/`pruned`
  from the first refinement so the "something moved" warning survives a join candidate
  (map-code-6), weak-entry pruning gets an absolute residual floor and the texts are corrected
  (map-code-9; honest cost: orbit-0.02 seed 3 worst 0.093 -> 0.272 mm). Step 4: drifted doubles
  after a loop closure join by case 1 (shared stickers, join within the noise) and case 2
  (>=3 pairs of one closure tried together, whole-map refinement without outlier rejection,
  RMS + side guards); stickers on the two faces of a plate never join; 1-2-pair closures stay
  open (map-code-5). Step 5: the measuring example counts missing stickers and all tables were
  re-measured dev beside branch; it showed the branch leaves out one correct sticker in normal
  seeds 6/7/8 and orbit-0.02 seeds 1/4 (dev: normal 7, orbit-0.035 seeds 3/7) — open, on the
  §4.10 list. Lost frames over the review: 1641 -> 1445 over 119 captures, none worse.
- 2026-12-25 (agent pool, branch `agent/j-20261224-224607-124a`) — **Align All: a wrong pair in the
  tree, and a pass Good although a Good pair contradicts it**
  (`docs/reports/2026-12-25-align-contested.md`). The tree order now follows the confirmation
  evidence (found in both directions > confirmed by the seeded reverse ICP only > unchecked), the
  cycle rule blames the weaker evidence, a pass contradicted by a Good confirmed pair is `contested`
  (never Good, "Another pair of scans says this pass lies elsewhere"), and a pass placed through a
  pair that was not Good itself is a guess (`GraphResult::uncertain`). The thin-dome case passes on
  Linux (pass 2: 1.27 deg / 7.12 mm Good -> 0.30 deg / 0.84 mm); the scraper `auto all` flip still
  happens (no pair finds the right pose) but reads as a guess, not Good; on the synthetic catalogue
  the one wrong-and-Good pass is fixed and no right placement loses its Good. Three hand-built tests,
  each verified to fail without its rule. Rule (c) ships own-edge only: the inheriting variant measured
  twice the cost (4 of 35 right placements lose Good against 2) and caught nothing extra. Pooled
  wrong-and-Good falls 11 to 8 (the 8 left are symmetric-scene flips whose pairs read Good); the 2 %
  right-placement budget is not met (5.7 %) and the report says so. Measurements: report §3.
- 2026-12-25 (agent pool, branch `agent/j-20261225-090940-774b`) — **Joint-review fixes: the doubts of placed passes**
  (`docs/reports/2026-12-25-joint-fixes-doubts.md`). Rule: a shown doubt goes away only when something new measured
  it away or the user placed the pass anew, never by Accept, Save, Reopen, Make Reference, Refine or a fit that ended
  where it began; `AlignState::verdict` is the one decision and the views ask it. Fixed: contradicted or unconfirmed
  placements never flip to Good after Accept/Reopen; deleting a placed pass closes the previews computed against it
  and Accept never overwrites a Reference; a fit ending where a weakly held pass was keeps the weak hold; Make
  Reference moves doubt, check and wall to the old reference instead of deleting them; Align Pass refuses while a
  Track Again result waits, Replace closes stale previews. Six commits, each with a test seen failing first.
- 2026-12-25 (agent pool, branch `agent/j-20261225-090939-2037`) — **Joint-review fixes, closing /
  saving / capturing** (report `docs/reports/2026-12-25-joint-fixes-close.md`; findings 2, 3, 5 and
  Make Reference are another worker's). Finding 1: a waiting Track Again result counts on every way
  out (Back / Discard Result, no Save while only it waits; a session end holds). Finding 4: a map
  capture whose stream ends is finished and the scanner stopped. Finding 6: a bundle without
  Keyframes drops `views.bin` instead of corrupting it. Finding 8: Track Again keeps the marker map
  only on a Global Marker run. Finding 9: the wall field belongs to its tab. Finding 10: a map
  capture takes no real pass id and bumps no generation. Tests seen failing first; simulator only.
- 2026-12-25 (agent pool, branch `agent/j-20261225-093047-d4ba`) — **How a project is named and
  saved** (the user's request; report `docs/reports/2026-12-25-save-dialog.md`, pictures
  `docs/reports/save-dialog/`). The Save card's one path line becomes **Name**, **Save in**
  (folder only, Browse…) and **Save as** (project folder / bundle), with the full resulting place
  below and a warning when something else is there; one function `storage::save_target` makes the
  target for the card, the direct save and close/quit, and the one `project_path` string is three
  values per tab. Names follow Windows' rules (`name_problem`), folders are checked
  (`folder_problem`), a pasted `.scancraftz` splits; the last card save's folder and form are
  kept in `settings.json` and default the next project (a gone drive: `Documents/ScanCraft`).
  Double-click on a never-saved project's tab edits its name in the tab (Enter/click elsewhere
  takes, Esc leaves, a refused name keeps the field open with the reason; works while a scan runs,
  not while a save runs; no app shortcut fires while the field has the keyboard); the tab menu
  gains Rename… and Save As…. The app bar's Save saves at once (a named never-saved project: the
  default place under its name; unnamed: the card) and a narrow arrow beside it opens Save As….
  Close and quit save through the card instead of the Windows Save As… dialog (`SaveProjectAs`,
  `awaiting_save_as`, `try_open_save_as` removed); a named project without a place saves to the
  default place directly and the close button says Save. New `--auto` steps `rename:`, `edittab`,
  `savename:`, `savein:`, `saveform:`. Four commits, one per step; the step-4 lines changed in the
  other worker's close/quit functions are listed in the report. Follow-ups: no app shortcut fires
  while a name field has the keys (testable seam `name_field_has_keys`, `c832eced`), and the window
  title shows the active project's given name (`ScanCraft <version> — <name>`; untitled, read-only
  and recovered keep the plain title, `ee500cde`).
- 2026-12-26 (branch `agent/hybrid-quality`) — **Hybrid HD with Feature / Color: smooth clouds, dark paint filled**
  (`docs/reports/2026-12-26-hybrid-quality.md`). New passes fuse into one layer (`SurfaceFilter::one_layer`, pass flag
  `one_layer_fusion`): scatter on a painted part 0.48 -> 0.16 mm. Pixels whose fringes are too weak take the speckle
  match (`DotFill::WeakFringes`, capture setting `hybrid_dots`), plane-fitted in the picture, fused with a tenth of the
  weight from one stored frame in three, and never used for a pose: in the tracked depth they let frames slide along
  the dark desk. Holes on the part 300 -> 89 mm2. Older passes keep their rules; Track Again applies the new ones.
  Four private replays keep the live poses to 0.0001 mm.
- 2026-12-26 (branch `agent/hand-turned`, on `agent/hybrid-quality`) — **Object turned by hand, tried with the AI mask**
  (`docs/reports/2026-12-26-hand-turned-ai-mask.md`). On two private Hybrid HD recordings SAM 2.1 follows the part in every
  picture (one box, 127 ms per picture on the graphics chip); tracking only the part places 60-75 % of the pictures live,
  about 0.1 mm from normal passes. Open: coming back after a loss. Fixed: the live AI always takes the newest picture
  (no queue). Trial tests in `live_ai_recorded.rs`; the app itself still has no live mask in Hybrid HD.
- 2026-12-26 (branch `agent/hand-turned`, evening) — **Object turned by hand, built** (same report, sections 7 and 8).
  Track Again has "Track only the object" (a box on one recorded picture, the AI follows it through all). The live mask
  works in Hybrid HD, handheld, Feature or Color: each frame waits for the AI's answers before and after it
  (`mask_wait.rs`), the record keeps one mask per frame and replays exactly. Tracker, for the object alone
  (`Tracker::set_object_only`): Color starts from colour and is placed by shape, after a loss too, but never on a round
  or flat view (`point_to_plane::hold`); a known side is found again however it is held (`rolled_starts`), one that fits
  both ways round waits; a place that sticks out beside the object's outline or shows other print is refused, and the
  first six pictures after a longer loss are not fused; the guard against sliding refuses one frame instead of half a
  second. Track Again on the two recordings: 981-996 of 1 062 and 689-692 of 763 pictures, Feature and Color alike. Live
  far fewer (a third to a half), best with Feature. Not tried with the scanner. No
  change for passes that track the whole view.
- 2026-12-26 (agent pool, branch `agent/j-20261225-235551-6543`) — **Continue Pass on a turntable: A/B/C
  fixed, D diagnosed and left open** (`docs/reports/2026-12-26-continue-turntable.md`). A: a continued
  session uses the pass's own platter (its region in the pass's frame, a second candidate for cutting
  before a place is found; a really changed platter stays on its own detection; saved and replayed behave
  like live). B: a return after the platter stopped during the loss is let through on `PlaceChecks`
  evidence as strong as Continue Pass asks — `RETURN_TURN` not widened. C: the look-alike check works in
  batches of 90 view pairs a frame with a fast pre-filter and finishes at once on the `recover_gap` path;
  worst frame 882 -> 147 ms in the bound test (work bounded in fits, not ms). The two number measurements
  before/after: wrong did not rise in any row. D not fixed: a smooth cylinder stores one keyframe
  (point-to-plane cannot see a turn about its own axis, the pose slides), so `sides_alike` has no two
  views far apart and never fires — the tester's 48/48 cases reproduced on the simulator; a part with a
  handle or slot is over-refused. Fix direction (ask whether the frame fits turned about the part's axis)
  written in open-issues 4.18. Simulator only, no scanner.
- 2026-12-26 (later, same branch) — **Continue Pass refuses a smooth round part** (point D fixed,
  `f137b8ae` + `0ff46a0d`, report updated). Root cause confirmed: one stored keyframe, pose span 0.0
  degrees, so the pair check had nothing to compare. New turned-frame check at the lock attempt asks
  whether the frame fits just as well turned about a model axis (symmetry axis from a circle fit over
  the side surfels, then the principal axes; deterministic, replay matches live); a frame showing a
  handle or relief fits worse turned and is still placed. Test `continue_pass_refuses_a_smooth_round_part`:
  48/48 cylinder cases refused "alike" (all 48 locked wrong before); `continue_pass_finds_a_round_part_whose_frame_shows_its_feature`:
  mug found at the sides showing its handle, refused at the smooth ones. Check time once per Continue:
  157.8 ms with 201 stored views on 4 cores. Both number measurements before/after: wrong did not rise
  and right did not fall in any row. scancraft-slam 189 passed, scancraft-pipeline all green. Open: the
  `recover_gap` return path runs only the pair check; on the flat-end cylinder scene a wide shallow flat
  still locks ~40 deg wrong at low noise and handle/slot are over-refused there (pre-existing,
  byte-identical before/after). Simulator only.
- 2026-12-26 (agent pool, branch `agent/j-20261226-134827-87b6`) — **The independent review's seven Continue Pass
  points, measured and answered** (report `docs/reports/2026-12-26-continue-turntable.md` section F; the review's
  measuring programs wired in as `continue_probes.rs`, point 0). Point 1 HIGH fixed (`2bd00012`): the turned-frame
  check runs whenever the stored-view pair list is empty — probe_round "platter off 25" arc 180: 26 of 32 wrong ->
  0 (all refused), new test fails on the base. Measured cost, written down in open-issues 4.18: on the platter
  scenes of `continue_pass_on_a_platter_in_numbers` the widened check refuses right places at known sides (three
  things 28 -> 19 right, uneven 19 -> 11, box 8 -> 0, wrong already 0 there) because a turned fit keeps its
  point-to-plane share on a flat platter; a visibility-gate follow-up was measured inert and reverted. probe_fuzz
  identical row by row; probe_continue wrong 700 -> 606 for right 512 -> 501. Point 2 measured, left as is (every
  probe_noise row identical on base, head and `c5a550b2`, where `looks_known` does not exist; the refusals come
  from the older residual fence). Point 3 fixed (`c7a47e5b`, shared `spread_views`/`locate_sweep_frames_for`),
  point 4 fixed (`271a79bd`, turned verdict re-asked after 5 frames), point 5 fixed (`d92a1147`, three tests each
  seen failing with its rule off). Point 6 measured, not changed: the late-loss crop widening (`volume_drift_mm`
  vs `step_drift_mm`) is identical in every metric on all 30 turntable-motion benchmark cases incl. the ten with
  losses of 77-170 frames, and in the pipeline loss tests (the old line fails
  `a_platter_stopped_during_an_unpaused_loss_recovers`, the new line passes it — better in that one place,
  worse nowhere). Point 7 written down (open-issues 4.18). Slam suite 196 passed, 9 ignored; pipeline 194
  passed, 24 ignored; app Continue tests 26 passed, 1 ignored. Simulator only, no scanner.
- 2026-12-26 (agent pool, branch `agent/j-20261225-215824-67b9`) — **Saving a long session no longer
  holds a second copy of all its pictures** (`docs/reports/2026-12-26-save-memory.md`, open-issues 4.18):
  a save built full copies of every pass's keyframes, views, clouds, merged model and mesh before
  writing (measured +207.8 MB over idle at 10 simulated passes, growing with the passes; the tester's
  15-pass session reached 7.3 GB and was killed on an 8 GB computer). Now `SaveInput` shares the merged
  model and mesh as `Arc`, and `write_project` loops the passes once, snapshotting one pass's keyframes
  under its tracker lock and streaming `keyframes.bin`, `views.bin`, the mask, the cleaned counts and
  the surface PLY record by record (`AtomicFile`, `KeyframesWriter`, `KeyframeViewsWriter`,
  `save_surface_ply_binary`, `ObjectMask::write_to`); the project file is written last, inside the same
  all-or-nothing staging. Measured after: +13.8 MB at 10 passes (9 % of idle, target 15 %), flat
  against the pass count; files byte for byte identical (folders and `.scancraftz`, A/B compared).
  The first leftover clean-up was found unsafe by independent review and replaced on the next branch;
  see the following entry. Open: re-measure the tester's real 15-pass case in the app; opening still
  holds every keyframe once (measured, no second copy there).
- 2026-12-26 (agent pool, branch `agent/j-20261226-010203-e1ad`) — **Interrupted saves recover before
  anything is deleted** (same report, open-issues 4.18): the review reproduced deletion of the only old
  and new copies between the two renames, and deletion of user/nested-project files by the recursive
  suffix cleanup. A save now writes `.scancraft-save.json` with owner and old/new SHA-256 before its
  first rename and `.scancraft-save.done` after placement. Open and Save recover first: all old copies
  go back while the project file is the recorded old one, a first save rolls forward only when every
  file verifies, and only a completed save's journal-listed hash-proven leftovers are removed. No
  record means touch nothing; unclear files, third/missing project versions and journals stay, and
  overlapping active saves keep their guard. Raw recordings are hard-linked or copied before the
  project file in every folder/bundle save arm, but their staging originals go only after the whole
  save succeeds; staging errors publish nothing and the next save retries them. A recorder registers
  before opening its file, an active recorder refuses the save and cannot be unlinked, and raw-folder
  enumeration errors keep the staging folder. Read-only open writes nothing and content-checks what
  it read. Stop/fail matrices cover every hooked `fsutil` operation of
  `project::save_carrying` in both link modes for overwrite, first save, Save As, added/removed files,
  identical project JSON and repeated saves; the app's ZIP rewrite and raw-copy helper have focused
  regressions, not their own stop matrices (equivalent per-operation matrices for those two app
  sequences stay open). A failed first Save as Bundle keeps its already-written working folder and
  names it in the error, so the ZIP failure cannot remove the only copy of a new scan. The streamed
  bytes and low-memory test are unchanged.
  Safe limit: an unrecorded staged file from a failure before the journal exists stays and blocks a
  retry rather than being truncated; its fate is a manual decision.
- 2026-12-26 (agent pool, branch `agent/j-20261226-054114-ffea`) — **Saving again after an
  interrupted save always works** (report `docs/reports/2026-12-26-save-memory.md` rewritten): the
  reviewed recovery (hash record of all files, `.save.tmp`/`.old.tmp`, rollback, done mark) was
  refused because a left staged file blocked every later save until the user deleted files by hand
  (full drive, kill while writing, rollback leftovers); the two fault tests failed on that branch.
  New design (`crates/scancraft-io/src/fsutil/save.rs`, fsutil.rs 2694 → 800 lines plus save.rs): a save writes
  the whole new set into its own `.scancraft-save-<id>/` folder, records it in `commit.json`
  (paths + byte lengths in swap order, project file last, optional flags, removals, owner, SHA-256
  of the old and new project file only), then swaps it in with replacing renames, project file
  last; an interrupted swap is only ever **finished**, never undone. Open (with the lock) and every
  save settle the folders first: a recorded swap whose project file is the recorded old or new one
  is finished; a third project version or no valid record is set aside as
  `unfinished-save-<date>-<n>/` (one plain sentence, never blocks, never read as project, not
  bundled, not mentioned again); a folder of a maybe-running program is left untouched and refuses
  with one sentence. A save that fails before its record deletes its own folder at once; one that
  fails mid-swap keeps record and folder and says saving again (or opening) finishes it; a failed
  removal keeps the record too (the fail matrix caught the lost removal). Read-only open writes
  nothing. Kept: streamed writing, low memory, byte-identical files, raw recordings linked/copied
  before the project file (not into the save folder) with originals removed only after success, the
  recorder registering before open, a failed first Save as Bundle keeping its working folder, the
  user's files and nested projects never touched. The matrices stop/fail at every hooked operation
  for six scenarios plus an old app version in between, and after every case require a clean Save
  to succeed and leave exactly its own files.
- 2026-12-26 (agent pool, branch `agent/j-20261226-113236-2cf8`) — **The eight reviewed save-recovery flaws fixed** (report `docs/reports/2026-12-26-save-memory.md`, section "Review fixes"): unreadable is not "no record" (four record states, ~2 s retry then one plain sentence; damaged record kept with a "may hold files of two saves" sentence; newer format refuses); a record names the folders it `supersedes` and carries open removals, so an old record never acts after a newer save succeeded; every place's earlier state (length + change time, 2 s tolerance, whole hours equal) plus a first/last-64-KiB fingerprint guards overwrites and removals; a vanished staged file is believed only in order and against its fingerprint; a remote owner counts as gone once this process holds the project lock (registry), the read-only look only while the lock file names them; a recorded-but-not-swapped first save counts as taken for Save As; a bundle working folder with save data is offered for recovery, never auto-discarded (all deletion paths audited); the read-only open verifies instead of calling a mix complete. Two rules written into `save.rs`: nothing is deleted unless certain it belongs to the interrupted save, and no state blocks saving or opening for ever. Matrices extended across two interrupted saves (38.7 s), save speed unchanged (10-pass bench, interleaved A/B), memory target still pinned. Windows GNU cross-check passed; no Windows run, no scanner.
- 2026-12-26 (same branch, second review pass) — **Follow-up fix in the save library**: a removal
  whose target's content could not be read as the record was written kept an empty fingerprint and
  ran on the place stamp alone (reachable on Windows when another program holds the file open);
  `swap_in` now skips it (rule a: nothing is deleted unless certain). Test failed first, then the
  fix; scancraft-io 120, driver 289, app 1004+1 passed, Windows cross-check exit 0. Report:
  `docs/reports/2026-12-26-save-memory.md` "Follow-up review finding".
- 2026-12-26 (agent pool, branch `agent/j-20261226-113236-2cf8`, run 3) — **Save recovery
  simplified** (report `docs/reports/2026-12-26-save-memory.md` rewritten): the third review's 14
  findings are answered by one rule instead of more states — a save that cannot finish goes back
  at once, so an unfinished swap exists only after a crash or power loss. Record format 2: swap
  file by file (old file into the save folder's `old/` first, project file last), any error while
  running puts everything back and says the disk is unchanged, an open or save then finishes
  (every staged file whole) or puts back (every old file there), finishing preferred, and what
  fits neither is moved aside as `unfinished-save-<date>-<n>/` with one sentence — never a block.
  One record at a time (supersedes, carried removals, record order gone); raw recordings: a failed
  copy removes its partial, an existing destination is judged (same recording → the longer stays;
  other content → a free name the capture record points at) instead of refusing. `save.rs` 2366 →
  1535 lines (tests moved to `fsutil/save/tests.rs`); kill/error/second-error matrices and all 14
  findings pinned by tests; io 122, driver 71 + revopoint 217, app 1009+1 passed, Windows
  cross-check exit 0. No Windows run, no scanner.
- 2026-12-26 (same branch, run 4) — **The fourth review's eight findings fixed** (report
  `docs/reports/2026-12-26-save-memory.md`, section "Fourth review"): whole-content SHA-256
  instead of 64 KiB-edge fingerprints and "swapped or not" from the staged file's existence (F1);
  the go-back restores every file it can and reports the one it cannot, the old hash is read with
  the ~2 s retries and an unreadable place fails the save before the record (F2); Add Project
  converts to the project root and settles like Open, with a read-only fallback (F3, F4);
  set-aside retries and always says its sentence, a save never writes a second record beside one
  that could not be disposed of (F5); a failed first save removes what it staged in the target
  (F6); one test per previously untested rule, each proven by switching the rule off (F7); the
  wording documents corrected (F8). Also: a finished swap whose clean-up failed is never put back
  by a later open, and the rule-8 free-name branch rolls the capture records back on failure and
  forwards them on success. The final verification round caught two faults of these changes, both
fixed with tests: the capture-record snapshot locked every pass (now only the records a free name
points at), and an unreadable removal target was skipped silently while the save claimed success
(now the save fails before the record, like a file's old content). `save.rs` 1535 → 1701,
`app_project.rs` 4071 → 4201 lines; 15 new tests, each seen failing without its fix; io 137,
driver 71 + revopoint 213, app 1013 passed, Windows cross-check exit 0. No Windows run, no scanner.
- 2026-12-27 (agent pool, branch `agent/j-20261226-113236-2cf8`, run 5) — **The second review's five
  findings fixed** (report `docs/reports/2026-12-26-save-memory.md`, section "Second review"): A — a
  failed save whose record is kept keeps the staged/copied recordings the finished project needs;
  B — the put-back leaves never-swapped files alone and says nothing about them; D — every error
  after a settle carries its notices (library and both app save arms); C — Add Project finds the
  root with `OpenTarget::of` like Open (a folder whose project file is not in place is settled, not
  refused) and takes the read-only look on `ReadOnlyFilesystem` lock failures too; E — staged files
  are hashed while written and the swap re-reads a place only when its stamp may have changed
  (record+hash+swap on a 2.93 GiB synthetic project: 3.85 s → 1.8–2.2 s first save, 7.93 s →
  5.2–6.5 s over existing). Also: the "only after a crash" texts corrected, an unused `mut self`
  removed, and the `staged_gone &&` condition given its switch-off test. Commits `41685f2b`,
  `90605245`, `8f6d01b5`, `72cee927`, `10194b7e`, `db9052c7`. No Windows run, no scanner.
- 2026-12-23 (agent pool, branch `agent/j-20261222-212535-cbdf`, simulator only) — **Check and refine a finished
  Feature or Color pass** (`docs/reports/2026-12-23-pass-refine-dense.md`): new crate `scancraft-refine`, not used by the
  app yet. Stored frames are registered to each other directly; groups that contradict the rest are set aside, drift is
  taken out, new poses are kept only if they predict hidden frames better. Wrong points in the bad benchmark passes
  27-38 % -> 0-1.4 % on six seeds (4 to 6 held out), no good pass worse, 8 s for 249 frames; round and flat parts are refused.
  Reworked on 2026-12-24 after a review (report section 10; `hard_passes` makes the review's passes).
  `track_bench --passes / --refine / --study`; `refine_pass PASS_FOLDER` checks a saved pass. Next: run it on real passes.
- 2026-12-24 (branch `agent/pass-check-real`) — **Pass check tested and fixed on nine private real passes** (`docs/reports/2026-12-24-pass-check-real.md`): sparse free-space coverage fallback, local quality adaptation, flat-face slide separation, honest weak-direction/unchecked summaries, exact block-sparse SSOR-PCG + caching (48.7–50.5 s for 1,182–1,206 frames on 8 threads, byte-exact 1 vs 8 threads), and pass-wide usual quality for unlinked groups. Controllers and boxes reach 0.0 % wrong with 0–1 unchecked frames; smooth jars drop to 0.0 % far with honest warnings; 0 right frames set aside across all nine passes; table-top handheld passes stay refused after an off-plane retry regressed against dot truth. All 194 tests pass (`--skip discovery`); held-out seeds 7 and 8 pass all "must" rules.
- 2026-12-25 (branch `agent/pass-check-fix`) — **Review of the pass check** (section "Review" of
  `docs/reports/2026-12-24-pass-check-real.md`): sparse views judged by the measured surface too, the refusal counts
  every link again, a second try without the loosened limits, a test per rule. Nine private passes unchanged but for one
  (6.8 -> 7.0 % wrong); simulator identical except one case worse and two better. Still open: a 10° jump half-way and a
  half pass turned by 72° can be left wrong or worse while reported as changed. No button in the app yet.
- 2026-12-25 (agent pool, branch `agent/j-20261225-140804-aea0`) — **Pass-check independent review fixes A–F** (section
  "Independent review fixes" of `docs/reports/2026-12-24-pass-check-real.md`): unclosed measured-surface free-space guard
  for thin walls (0 right aside on fins/heatsink), self-contradiction check and split on `main` (sparse `sym`/`driftturn`
  all 9 seeds to 0.0 % wrong, 0 right aside), refusal on unproved `few` moves + strict-retry margin (0/180 good short and
  0/12 `probe5` passes changed), no carrying unchecked groups across a jump (`half-way 10` 216 passes 31.2 -> 0.3 %),
  truthful summaries with flat-surface 90°/180° warning, and stronger evidence for 1–2 frame set-asides + midpoint
  flat-slide test. `scancraft-refine`: 61/61 tests pass (233 s). Private real passes and UI not tested here.
- 2026-12-26 (agent pool, branch `agent/j-20261226-000319-4400`) — **Third pass-check review fixes** (section
  "Third review fixes" of `docs/reports/2026-12-24-pass-check-real.md`): kept places proven against the settled
  frames (`brick fifthturn` wrong 20.5/19.8 % -> 0.0 %), whole-pass moves refused within pair-fit noise
  (fault-free small/far passes left bit-for-bit as stored), flat-turn warning only on passes the check changed,
  summaries rewritten in plain words, and a progress callback beside the cancel flag (cancel measured
  0.00-0.02 s). Finding 6 (unchecked frame carried further off) measured three ways and left as it was —
  staying makes gap passes more wrong, setting aside drops 14 right frames per gap case. One target miss,
  stated with numbers in the report: 7 of 741 `hard_passes` passes (`block gap N first 3 half`, seeds
  4411/5522/6633) the old code repaired are now honestly refused (one frame left at 3.0°/13.3 mm, inside the
  10°/40 mm target). `scancraft-refine` 21 + 45 tests pass. Private real passes and UI not tested here.
- 2026-12-26 (agent pool, branch `agent/j-20261226-000319-4400`, run 2) — **Third pass-check review,
  finding 6 fixed** (`7a2411b1`): an unchecked group's candidate places are now ordered by evidence
  (non-contradicted first, best fit first, stable sort) in `refine.rs::places()`, so a frame whose stored
  place fits the settled frames best stays bit for bit and the summary says so ("N left where they were
  stored"), instead of being carried off by a far frame's correction; silent ties keep the listed order, so
  the gap repairs are unchanged. The review's case (`bracket long 600 drift 3`, seed 4411) goes from worst
  2.00°/8.9 mm -> 2.67°/12.0 mm to -> 0.16°/0.64 mm, wrong 33.0 -> 0.0 %; in 741 `hard_passes` passes exactly
  that one pass changes, everything else bit-identical; review matrices (known + fresh seeds 6111/7222/8333)
  unchanged. New test fails on the old code. Report: "Third review fixes, run 2" in
  `docs/reports/2026-12-24-pass-check-real.md`. `scancraft-refine` 21 + 46 tests pass. Private real passes
  and UI not tested here.
- 2026-12-26 (agent pool, branch `agent/j-20261226-084456-bd32`) — **Check Pass… in the app**
  (`docs/reports/2026-12-26-check-pass-button.md`): the pass check has its button beside Track Again…,
  disabled with the library's own refusal (`refusal_facts`) as its tooltip, asked on every frame with
  counts and flags only. The run is a background job on a copy of the stored frames (frame times from
  the tracking log as `refine_pass.rs` reads them), with the library's progress and Cancel; a panic is
  a failed job. The answer says in plain words whether the pass was found good (`Report::found_good`)
  or could not be judged (`Report::judged`), or what changed (moved median/largest mm at each frame's
  centroid, set aside, not checked, the library's warnings), with New / Before / Both and Use the
  Result / Reject. One shared "a result waits" mechanism (`result_waits` / `result_first`) replaced the
  Track-Again-only copies. Use the Result is one undo step named "Check Pass" on a new tracker built
  from `report.apply(frames)` by the reopen rebuild; set-aside frames marked discarded; colour pictures
  move with their frames; the pass keeps its coordinates, cleaning and the table cut go with "clean it
  again"; the optional `checked_pass` field (date, build, counts, mm) is saved with the project. Track
  Again's frame link compares against the poses the pass holds now (`RunInput::current_poses`). Script
  steps `checkpass[:id]`, `checkrun`, `checkcancel`, `checkview:new|before|both`, `usecheck`,
  `checkreject`/`rejectcheck`, the screenshot aid `checkfault:<deg>`. Library accessors only in
  `scancraft-refine` (`refusal_facts`, `judged`, `found_good`, `partly_judged`); merge repairs
  `1cf19a8e`, `2fd09fc9`. Looking at the Xvfb screenshots fixed three faults (`c33942ae`): the
  cut-off move row (now Median/Largest move), proposal layers never polled for their background
  colour, and the renderer not re-uploading them (colour_upload folded into the generation, Track
  Again's New view had the same gap). Pictures `docs/design/check-pass/` (271 KB). App suite 989
  passed, refine 25+46, slam 185, pipeline pass_refine 1; real passes and a Windows window not
  tried. Design: `docs/architecture/scan-sessions.md` "Check Pass", open-issues §4.21.
- 2026-12-26 (agent pool, branch `agent/j-20261226-084456-bd32`, run 3, commits `c6bf97a0`..`4bd30e4b`)
  — **Check Pass read-through: five faults fixed**, one commit each, each with a test that fails on
  `0689e5ef` and passes now (report `docs/reports/2026-12-26-check-pass-button.md` "Fixes after the
  read-through"). (1) A colour picture is matched among ALL log rows with its frame number by the
  place it was taken from (sensor pose vs stored pose, 0.05 mm/0.05°) with time as second hint —
  continued passes share frame numbers between sessions (`0b381b78`, on `c6bf97a0` mock frame-number
  offset). (2) Pictures of tracked-but-unstored frames move by the nearest stored frame in time in
  their session (3 median gaps, 250 ms..10 s); far ones are left out when their session moved
  (`b15f4e88`). (3) Pictures of set-aside frames leave the pass with them; set-aside frames are
  never neighbours; bringing a frame back singly does not bring its picture back (`b388dccc`; the
  test tips a third of the pass about a horizontal axis — an upright turn leaves the table in its
  own plane and the check still fits the frames on it). (4) Track Again's frame link uses only rows
  whose stored frame the pass holds and did not set aside (`f2578c7d`). (5) Move numbers measure
  each frame's own surface from 0.05 mm on, with the largest turn from 0.5°, in card, toast, record
  (`max_deg`), tooltip and log (`4bd30e4b`; the 6°-turn scenario reads 24 moved / median 16.57 mm /
  largest 16.80 mm / 6.0° where the centroid measure said largest 2.30 mm). Every reader of a stored
  frame's or picture's pose in `apps/scancraft/src` listed in the report; only `frame_link` mixed
  log and present poses. Fail-on-`0689e5ef` batch: all five tests fail there (outputs in the
  report), pass now; full app suite, refine, color and the Windows cross check re-run green.
- 2026-12-27 (agent pool, branch `agent/j-20261226-084456-bd32`, run 4, commits `19e199de`..`f2cfce8c`)
  — **Check Pass round 2: the independent review's nine findings fixed** (report
  `docs/reports/2026-12-26-check-pass-button.md`, section "Round 2"). (1) A picture is matched by
  pose against all stored frames first — no log needed — and the log only breaks ties (exact tie =
  no agreement); (2) Track Again keeps a row→frame map (`TrackedAgain::row_frames`) so the frame
  link survives Track Again after a check; (3) the card's sentences are built from the app's own
  gated numbers (one set, not the library's 69 vs the app's 24); (4) the run moves frames instead
  of cloning and applies only when something changed (measured at 762 frames: peak 2.27 → 1.45
  copies, the answer holds 1.13 → 0); (5) Marker / Global Marker passes are refused by tracking
  mode; (6) an answer is dropped when the pass's frames change (count compared every frame);
  (7) the library's share is scaled into the first 90 % and the app names its own building stage,
  with cancel honoured in the late phase (enforced in-run and at delivery); (8) thirteen tests pin
  the rules no test noticed, each proven by breaking the rule in a scratch copy (16 single
  mutations all noticed; the late cancel noticed as a pair because it is enforced twice); one
  test was rewritten after its first version missed a mutation (clean project → unsaved project);
  (9) the continued-pass picture test waits for what it needs (5/5 stable runs). Every fix has a
  test that fails on `b5023ac0` (failing outputs quoted in the report). Final verification on the
  clean tree: app suite 1011 passed / 0 failed (exit 0), refine 25 + 46, color 16, Windows cross
  check exit 0. Found on the way: restoring mutated files with preserved mtimes made cargo reuse
  the mutated build for later runs — one suite run was invalidated this way and re-run clean
  after touching the sources.
- 2026-12-27 (agent pool, branch `agent/j-20261227-033629-00d6`) — **Colour features found ahead while frames wait for the AI mask** (`docs/reports/2026-12-27-color-ahead.md`): Hybrid HD + Color with the live AI mask on finds the picture-only part of a frame's colour observation (greyscale, corners, descriptors) on the frame pool while the frame waits for the AI, instead of on the scan worker's thread — the same "prepared" way as Hybrid HD's stereo. Prepared features carry the detector settings they were found with and are used only when those match the settings the frame needs, so every pose is bit-for-bit the in-place one; three A/B tests (color unit, pipeline pool vs sequential with and without mask, app simulator pass with waiting frames) compare both ways. Pool window 8 ≤ the 20 frames that may wait; a dropped frame leaves nothing behind; stop waits at most one picture. Replay and Track Again unchanged (option off, no pool). Simulator: the in-place search 2.14 → 0.04 ms/picture on the worker (50 of 51 pictures covered), worker iteration 34.5 → 27.5 ms. KnownPrint measured (0.02 + 0.13 ms/picture) and left alone. No scanner used.
- 2026-12-27 (agent pool, branch `agent/j-20261226-113236-2cf8`, run 6) — **The third review's
  three error-path points fixed** (report `docs/reports/2026-12-26-save-memory.md`, section "Third
  review"): errors after a settle carry its warning (bundle arm's `work.save`/`save_as`, Add
  Project's read); the put-back leaves a place alone only while `old/` holds no copy of it (a
  foreign write between the two renames is now reported as changed, a foreign deletion of a
  never-swapped file says nothing); a settle sentence is no longer repeated per layer (it appeared
  three times in one message when the set-aside itself failed). Each fix has a test seen failing
  first — the app test reproduced the review's exact triple pre-fix. Also the finding-E wording
  corrected (no put-back runs on a successful swap). Commits `855fcb23`, `38d59063`. io 146
  passed, app save_recovery 28 + save_memory 4 passed, Windows cross-check exit 0. No Windows run,
  no scanner.
- 2026-12-27 (`agent/combined-1227`) — **Color ahead, measured on recorded hand-turned passes:** no gain as merged,
  85 % of the pictures were searched twice (the pool used the ordinary threshold, a small object needs the halved one).
  The pool now searches with the settings the last picture left behind: 61 -> 50 ms per picture, about 40 % / 20 % more
  pictures placed in the two recordings. Found on the way: a wrong place after a loss is sometimes kept (open-issues 4.19).
- 2026-12-27 (`agent/combined-1227`) — **Hand-turned: a slip in a fast turn no longer leaves a second surface.** Wrong places
  came from a slip in normal tracking (17-25 degrees within three pictures, twice the usual residual), not from the return
  after a loss. `recovery.rs::Doubt`: such a place is followed, not stored, until the object fits as before; given up after
  20 pictures. Color live, 8 runs each: wrong pictures kept 21 -> 0. Report `2026-12-27-hand-turned-slip.md`.
- 2026-12-27 (branch `agent/combined-1227`) — Crash with a pass of more than 5.6 million points fixed: the points of
  a layer are split over several graphics buffers, and a graphics error no longer ends the app (open-issues 4.22).
- 2026-12-27 (branch `agent/hybrid-time-gap`) — Handheld Hybrid HD lost pictures although the object was in view: the
  fringes are about 30 ms older than the dots, so movement shifts them past the matcher's 1.5 px search. The shift is
  measured per picture (`scancraft-hybrid/src/movement.rs`): 390 -> 164 lost pictures in four recorded passes. Capture
  setting `hybrid_movement`; report `2026-12-27-hybrid-time-gap.md`, open-issues 4.24.
- 2026-12-27 (agent pool, branch `agent/j-20261227-095445-d2bd`) — **Cross Lines + Feature: the laser cross without
  stickers** (`docs/reports/2026-12-27-cross-lines-feature.md`). Same format-7 lines + dots stream and byte-identical
  depth start as Cross Lines + Color (13 DSP messages; the Wi-Fi white fill always skipped, the RGB stream and
  pictures follow Record colour on Wi-Fi and are never sent over USB; verified against the request-sequence
  fixture), tracked on the geometry of the dots alone
  (`DotsPose::new(lo, hi, false)`). Mode table, USB carry-over, exposure rules, depth window, pills, Check Pass
  refusal, Track Again (Color recording re-trackable as Feature, back only with pictures), replay all answer for it;
  live AI mask not possible (no depth image to cut). Mock sends the dot pair; simulator tests: shaped part handheld
  within the Color variant's own limits (2.80 vs 2.91 deg), round unmarked part wrong-while-claiming identical to
  Hybrid HD + Feature (115/120 both), 5-frame loss recovers, Stop/Continue resumes. Open: turntable capture on a
  shaped scene loses most frames, an 11-frame loss does not re-localise, no scanner run yet. `dots_replay` prints
  both variants' placed/lost and the distance between their paths. The (Cross Lines, Color) / Feature audit also
  fixed `streams/laser.rs::usb_restart` (design-only, not wired in), which had counted Feature as a plain-stream mode.
- 2026-12-27 (branch `agent/cross-tracking`) — Cross Lines + Color / Feature on the user's desk recording: the dot tracker no
  longer starts on unlit pictures and tracks handheld on the dots' whole range (`wide_dots`, recorded per session);
  `docs/reports/2026-12-27-cross-lines-desk.md`. `dots_replay` now uses the scanner's own laser model.
- 2026-12-27 (agent pool, branch `agent/j-20261227-053524-0a47`) — **Check Pass judges a gap side by
  its own view difference** (report `2026-12-26-check-pass-button.md`, section "Gaps and drift"): the
  first gap-aware version is out; linking, grouping, solving, the main part and `max_set_aside` are the
  base check's, and only the set-aside verdict changed — fit alone may set a part aside only against
  right pairs of this pass whose views differ as much, seen-through against their share, and where the
  pass measured no such pair the part stays. On drift+gap scenes (300-1000 frames, 5-15° drift, 5-15
  gaps) the base and the new rule repair all nine completely while the first version set up to 391
  frames aside and left 44-100 % wrong; `hard_passes` seeds 1/9/6111 are bit for bit unchanged; the app
  gap test leaves good passes whole and sets no good frame aside in 30 counter-cases. Known
  consequence: a side turned 90° (or 12° across a long gap) can be left not checked when the pass's own
  right pairs at that view difference fit or see through as poorly.
- 2026-12-27 (agent pool, branch `agent/j-20261227-095452-6921`) — **Settings window** (open-issues 4.17,
  `docs/reports/2026-12-27-settings-window.md`): one window (gear in the app bar, its menu "Settings…", Ctrl+comma)
  with four sections and ten settings — default project folder and form, bundle contents, unpack folder, record raw,
  scanner IP, marker candidates, marker map folder, export folder and format, AI models status with buttons to the
  existing card. Every setting says what it is for and resets to its default; changes store at once; a default set
  here is never overwritten by a single save or export; folder changes never move files (a missing folder is offered
  to be created, an unwritable one refused); `settings.json` keeps unknown fields, sets a damaged file aside with one
  message, and merges so two instances never lose each other's change; the settings that would disturb a running scan
  or job are disabled with the reason. New `Prefs` fields and the merging save in `storage.rs`, window in
  `ui_settings.rs`, logic in `app_settings.rs`; `--auto` steps `settings[:section]`, `setting:<key>:<value>`,
  `settingreset:<key>`, `settingsclose`. Not yet clicked through in a real window.
- 2026-12-27 (same branch, review fixes `f7c99246`..`81e045e0`) — **Settings window review, nine findings fixed**
  (report `docs/reports/2026-12-27-settings-window.md` section "After the review"): the default export format now
  applies at start and after a change (`refresh_export_defaults` in `apply_prefs_loaded`, the chosen flag cleared on
  change and card close); Reset asks `setting_blocked` first (a reset during a map capture no longer drops the capture
  slot); `save_merging` rewritten (no file or a damaged one writes the whole in-memory settings and says so, an
  unreadable one refuses the save; object values merge field by field and working-folder roots are reconciled into the
  past roots, so two instances keep both changes); choosing the folder already shown stores it; Choose… for the unpack
  folder goes through `apply_folder_path` like typing; folder fields commit only on Enter or a real edit (Esc and window
  close discard, stable egui field ids); `--connect` keeps only a valid IPv4; the Open dialog starts at the default
  folder. Each fix has a test seen failing with the fix switched off. The three `check_pass*` colour-picture tests fail
  intermittently under load, pre-existing at `5d0f8549` and unrelated (they pass alone).
- 2026-12-27 (agent pool, branch `agent/j-20261227-095445-d2bd`, run 4) — **Review fixes for Cross Lines +
  Feature** (report `docs/reports/2026-12-27-cross-lines-feature.md`, "After the review"). F1: dot-tracked Cross
  Lines (Feature and Color) never calibrate laser planes from their own frames or save them — without stored
  planes they give no line points and say to scan once with Marker tracking first (`LaserPlanesChoice::StoredOnly`
  / `NoPlanes`, `LaserLineDepth::require_stored_planes`; replay of a plane-less session gives no points, never the
  local cache). F2: picking Cross Lines chooses Marker, not carried-over Feature (Feature stays on the tracking
  dropdown). F3 root-caused, not fixed: Continue Pass through the real path places 0 frames — the inner dot tracker
  is seeded with the sparse outer line model but sees dense dot depth, so it never locates; with a model matching
  its sensor it places 10-17/20; nothing is fused meanwhile (pinned); the fix needs a dot-depth model persisted
  with the pass or rebuilt from its recording. F4: the report's "recovery not merged" reason was wrong (it is in
  the base); the 11-frame Feature-vs-Color difference is measured and open.
- 2026-12-27 (branch `agent/ai-easy`, part 1) — **AI Object**: one name and icon for "AI Mask" / "AI Segment" on Scan
  and Clean (`ai_object.rs`, `ui-wording.md`), engine words only in a closed `kit::details` fold, AI Models dialog
  reworded. Clean: one click finds the object in all pictures by itself; pictures without it have no vote and are
  counted; everything that goes is red; Cancel, closing, another tool and Undo stop the run between pictures (Undo and
  the tool follow when it ended); starts on the best picture, works on the selected pass, offers the next one. The
  models sit behind `ai_segment::PictureFinder`, tests use a stand-in. Not tried with the real models or in a window.
  Left out: open-issues 4.26.
- 2026-12-27 (branch `agent/ai-easy`, part 2) — **AI Object on Scan**: "Capture: Everything / Only the Object" in Scan
  Setup and in the card, with the reason and one button where the setup cannot do it; the ribbon button is the switch; a
  large colour picture to click the object in (`ui_ai_choose.rs`, `app_only_object.rs`); one state behind dock, card,
  caption and alert; after Stop how many frames were left out and why; the choice ends with the scanner, the tab and the
  project. What is captured did not change. AI Models from both cards, Remove asks first, the app goes on after an
  install, tests can no longer touch installed models. Simulator and stand-ins only, layout looked at off screen; real
  models, scanner and window not tried. Suite 1113 passed, 3 unstable Check Pass tests failed (they pass alone). Report
  `2026-12-27-ai-object-easy.md`, open-issues 4.26.
- 2026-12-27 (branch `agent/ai-easy`, review fixes) — Seven review findings, all real, each fixed with a test seen
  failing without it: Save is grey while AI Object looks for the object (`tool_blocked`; the save was thrown away and
  `saving` stayed set); "Not the Object" ends with the object; the tooltip of Choose Again tells the truth for a lost
  object, and the button is not offered where it does nothing; missing faster models are still said after an install
  from Scan and in the card; "Same object as the last pass" needs that pass; "captured whole" comes before "models not
  installed". Suite 1120 passed, 2 unstable Check Pass tests failed (they pass alone). Nothing tried in the window.
- 2026-12-27 (branch `agent/ai-easy`, tried with the real models) — In the app window on a handheld controller scan
  (Radeon 890M, 512 px models) one click kept 1,580 of 1,878,598 points: one field of the camouflage pattern. Measured on
  11 views: a click finds the whole object in 28 % (512 px) / 60 % (1024 px), a box in all of them, and the AI's score
  does not tell the two apart. So the **box comes first** in Clean and Scan and in every text (`ImagePick::corner`,
  `ui_viewport::object_gesture`); clicks correct it, a box voids earlier clicks (`AiPicking::counting_picks`), and very
  little kept after clicks alone warns. Same pass with one box: 456,312 points, the whole controller; the other pass
  422,950. Script steps `aipicture`, `aiclick`, `ainot`, `aibox`, `onlyobject`, `objectpicture`. A real scan is open.
- 2026-12-27 (branch `agent/combined-1227`) — **Continue Pass for Cross Lines on the dot pattern** (open-issues 4.25;
  report `docs/reports/2026-12-27-cross-lines-feature.md`, last section). The dot model's shape alone does not find the
  place on a desk, so the pass keeps the corners of its colour pictures (`scancraft-slam/src/place.rs`,
  `scancraft-color/src/places.rs`, `scancraft-pipeline/src/place.rs`), saved as the optional `pass-<id>/places.bin` with
  a key over the stored poses; setting `dot_place` per session, older records replay bit for bit. Real recording cut
  in two: located with the 2nd picture, 47 of 47 placeable pictures placed (Feature: median 0.9 mm, worst 1.8 mm from
  the uncut run). A pass without the file is refused before the capture. Also: the tracker's k-d tree no longer
  panics on large models with points tied by chance. Not tried live; turntable passes unchanged.
- 2026-12-27 (branch `agent/combined-1227`, review of the entry above) — Eight findings checked, five fixed (two of them the
  same), one documented, two refuted (report, "After its review"). Cross Lines + Feature records colour over USB as well
  (Continue Pass needs the pictures; same requests as Cross Lines + Color, **not run on the scanner yet**), the refusal and the setup
  name missing colour as the reason, turntable passes in this mode are refused (0 pictures placed in 32 simulator runs), an
  unreadable `places.bin` survives a save, and the places of a discarded stretch come back with Undo. Stated limit: a print
  that repeats can place the scanner one period off when only one copy was scanned.
- 2026-12-27 (agent pool, branch `agent/j-20261227-202525-3ff0`) — **One picture may wait for the live AI mask**
  (`docs/reports/2026-12-27-one-picture-waits.md`): a slot (mutex + condvar) replaces the jobs channel and holds one
  picture while the measured pace says the AI keeps up (smoothed AI time per answer vs smoothed picture distance,
  first 3 answers left out, mean of last 8, enter at 90 %, exit at 100 %, 4 samples each); a newer picture takes a
  waiting one's place; clicks/boxes/resets unchanged and never wait in the slot; reset/pause/AI-off/pace-turn drop a
  waiter, and a dropped runner only closes the slot so the helper still runs a handed-over picture once before it
  exits (a click survives a preview restart — without that, two only_object tests stalled one run in four); the reply
  channel holds two answers; `frames_waited` (optional) in capture.json. 13 simulator tests with a channel-driven
  stand-in (48/33 ms at 47 ms: 13 of 40 lost before, 4 during the ramp then none, 14 waited; a 120 ms AI identical to
  today). No GPU, no scanner, no window.
- 2026-12-28 (agent pool, branch `agent/j-20261227-202525-3ff0`, run 3) — **Review fixes for one-picture-waits**
  (`docs/reports/2026-12-27-one-picture-waits.md`, section "After the review"; all five findings held): `drop_waiting`
  never destroys a handed-over click/box/reset (a pause dropped it in the same worker iteration); a new lock that
  cannot go through drops the old lock's waiting picture at once; the gap estimate is the median of the window (one
  long gap no longer makes a slow AI "keep up"); the pace samples total_ms + anchor_ms; tests pin the enter limit,
  the exit limit and the warm-up. 19 `live_ai_wait` tests, each new one seen failing with its fix reverted.
- 2026-12-28 (branch `agent/joint-color`) — **Joint colour and shape fit for turntable Color passes, joined, off for new
  passes** (`docs/reports/2026-12-28-turntable-firm.md`): the study's branch merged onto `agent/combined-1228`; the place
  search of Continue Pass keeps the shared `fit_pose`. Capture version 2 now means weight 8 instead of 3: against the
  marker stickers on the turntable (five recordings, four depth seeds) the mean 95 % position error is 26.2 mm for plain
  Color, 2.1 mm at weight 3 and 1.8 mm at weight 8, with no lost picture. Plain Color is unchanged to the last digit.
  Windows: scancraft-slam, -color, -pipeline all pass, app 1186 passed, 0 failed, 41 ignored. No scanner used; whether it
  becomes the default is the owner's decision.
- 2026-12-27/28 (agent pool, branch `agent/j-20261227-214842-d450`) — **Seven small faults, each with a test seen failing on the base code** (`docs/reports/2026-12-28-small-faults.md`): the AI engine slot recovers after a panic in the model (`Slot::lock_recovering`); the segment memory bank treats falling picture numbers like rising ones (AI Object's way back; forward walks byte-identical, A/B test); Esc closes the window on top first (AI Models card is now an egui modal, floating windows shown in stacking order, Ctrl+comma refused over the card, its width clamped to the window as the old Window did — measured: egui routes Esc to a newly opened modal from its third show, tests give it two frames); over the graphics card's buffer limit the renderer plans on the CPU what fits (whole / index ranges / parts), counts what is not shown and the app says it as a warning; app test temp folders register in a thread-local and go when the test's thread ends, also on a panic (0 new leftovers of the full suite run); Clean's 3D view with AI Object open is pinned by two tests through a new `ui_viewport::scene_frame` seam — no fault found, the open/close paths never touch pass visibility; the left-out reasons after Stop carry their unit ("1 frame while the object was lost") and all are listed. Full app suite 1174 passed, 0 failed, 41 ignored; Windows cross-check exit 0. No GPU, no scanner, no Windows window here; the render upload arms are CPU-tested only.
- 2026-12-28 (agent pool, branch `agent/j-20261227-214842-d450`, run 3) — **Review follow-up: the warm-up panic** (`docs/reports/2026-12-28-small-faults.md` "After the review", commit `bf89b593`): the review of the seven-faults branch found one medium fault — a panic in the model during a background warm-up left `warming_live` set until restart (every later warm-up deflected, the Scan card stuck on "Getting the AI ready…", no failure said). `warm_loop` now catches the panic (`catch_unwind` around the load; a whole-loop drop guard was rejected — on the re-take exit the flag belongs to the new thread), clears the flag like on every other exit, and notes the failure in plain words (`SharedAiEngine::warm_up_failure`), which `object_state`/`object_phase_message` say as `ObjectState::Held` on the card, dock, picture and pill while a chosen object waits; only panics are noted (an Err load is already said by the worker as `LivePhase::Unavailable`). Three tests, each seen failing on the reversion build. Also checked the review's notes: the `session_close.rs:1218` panic in a debug build is the test's own deliberate, caught panic (all 19 session_close tests pass in dev); the Esc inspector-before-picture order is pre-existing and measured to overlap at the minimum 1100×680 (left for the owner, not a counted finding). Full app suite 1177 passed, 0 failed, 41 ignored; Windows cross-check exit 0. No GPU, no scanner, no Windows window.
- 2026-12-28 (agent pool, branch `agent/j-20261228-065450-9175`) — **Live AI mask: three replay faults fixed** (`docs/reports/2026-12-28-live-fixes.md`): a gate is placed by counting the recorded frames between the tracking rows, not by arithmetic on milliseconds — held and track-only frames no longer fuse with a stale mask in Track Again, and a stretch whose counts disagree is held, never guessed; the replay's pose and depth history is keyed by the live frame number as the live worker keys it, so a replay moves a lagging mask exactly as live did on the POP 4's uneven frame pairs (0.00008 mm against live, was 0.053 mm); a lock taken over from the preview waits for its first answer instead of asking for a box. `live_mask.bin` unchanged (its reader is strict: a new tag would break older apps). Every new test seen failing with its fix reverted. Simulator and stand-in backends only; no GPU, scanner or Windows window.
- 2026-12-28 (agent pool, branch `agent/j-20261228-065441-4404`) — **Five faults in saving, reopening and checking projects fixed** (`docs/reports/2026-12-28-files-fixes.md`, each with a test seen failing on the old code): Check Pass refuses a pass with a part that could not be read, at the run and at Use the Result, and Track Again's Replace / Keep Both got the same use-time re-check (the cleaning family, Make Reference and Reset Cleaning were audited and have no such fault); the first save of a legacy `project.json` folder now swaps the project file before the moved stub and opening `project.json` finishes an interrupted save (kill matrix over all 86 operation boundaries, opened every way); `TrackedAgain::row_keyframe` decides by session, not by the scanner's clock; a bundle saved without the results carries no entries for them (the folder keeps its own); a deleted pass in a bundle's working folder is not an unsaved change. No scanner, no Windows window; the live-path files of the parallel job were left alone.
- 2026-12-28 (original PC, branch `agent/joint-shape-holds`) — **Colour geometry version 4 checked on the ten turntable
  recordings, rule for pictures without print changed** (`docs/reports/2026-12-28-turntable-firm.md`, last section). Without
  print a round part is dropped, a part whose shape holds its turn (measured on the pictures colour placed) goes on by shape:
  60 dark pictures of every 400 cost the recorded controller 855 of 1087 and 1143 of 1298 pictures before, none now, at most
  1.8 degrees off; the jar still loses most of the pass instead of being placed up to 35 degrees off. Only what moved places
  such a picture (with the still background in, a simulated part followed the table, 29 degrees off), and the colour map keeps
  growing. Normal recordings: 0 lost, version 3's figures. Open: finding the way back to older colour views; the limit rests on
  two parts. No scanner used.
- 2026-12-28 (agent pool, branch `agent/j-20261228-081415-5253`) — **The two panic faults the small-faults review left open** (`docs/reports/2026-12-28-ai-panics.md`): (1) the warm-up failure note ("AI Object could not be started") is now cleared by any successful load of the live slot (`load_fast_slot`, the wrapper the worker's helper loads through via `with_live_segmenter_meta`) and by a warm-up request that finds the engine already loaded — before, only `warm_loop` cleared it and `warm_up_live_with` returned early once the helper had loaded the model, so the stale note showed on every later NeedsClick/Locking although the AI worked; (2) a panic of the model in the live helper thread is caught (`catch_unwind` around `backend.with_session`; helper thread and its replies only, nothing moved or renamed) and answered as `Reply::Failed("AI Object stopped: …")` exactly like an error today — the scan is told in plain words, pictures are held (`LivePhase::Unavailable` -> `Gate::Hold`; nothing fused without an AI answer), the loop goes on so a new click or box tries again (the engine slot recovers from the poisoned lock and reloads; a plain picture meanwhile fails cleanly on the fresh segmenter's empty memory), a picture waiting in the slot still runs, and Stop/Pause/reset work at once. Tests with stand-in backends that panic (on load, on the first lock, while following, with a picture waiting, once then working), a worker-level test and an app-level test for the note; the old silent-death panic test rewritten to the new behaviour. Every new test seen failing on the reversion build (behavioral hunks reverted, test API kept; all pre-existing controls passed there). Full app suite 1211 passed, 0 failed, 41 ignored; Windows cross-check exit 0. No GPU, no scanner, no real models, no Windows window.
- 2026-12-28 (agent pool, branch `agent/j-20261228-081415-5253`, run 3) — **Review fixes for the AI panics work** (`docs/reports/2026-12-28-ai-panics.md`, "After the review"; commits `6531d2a7`, `67bced8d`): all three findings held. A panic while following now forgets the lock — the panic unwound through the engine slot, which reloads the model with an empty memory, but the memo kept the old lock, so plain pictures failed with an internal error that replaced the told "AI Object stopped" reason, the card kept the object "chosen" after Stop, and an exclusion started a new lock from the old anchor point whose mask was fused; the panic arm now resets the memo (plain pictures answered Idle, the reason kept, a new click locks again). The warm-up note clearing on the helper's load path is now tested through a generic `with_fast_slot` seam (mutation proof: removing the wrap fails three tests). Stand-ins now forget on panic like the real engine; every new/updated test seen failing without its fix. Full suite and Windows cross-check green. No GPU, no scanner, no real models, no Windows window.
- 2026-12-28 (agent pool, branch `agent/j-20261228-081415-5253`, run 5) — **Second-review fixes for the AI panics work** (`docs/reports/2026-12-28-ai-panics.md`, "Second review"; commit `ccd94042`): the new medium finding held — after a crash in "Not the Object" mode the large picture silently ignored every click and box (the panic arm forgot the lock but left `click_excludes` set, so every gesture became an exclusion `run_job` dropped unheard while the switch showed "Object"); fixed at both layers (`step_only_object` clears the mode whenever no lock is held; the picture gates the gesture on `object_chosen()`). The review's uncounted minor note also held, with a real effect: the panic arm left `lock_prompts` set, and a later capture inherited the forgotten click and wrote it into its record after 30 mask-less frames (the post-scan tool seeds from them) — the arm now clears the prompts with the memo. Four tests, each seen failing without its fix (0 passed / 4 failed before; per-fix reversion proofs in the report). Full suite 1217 passed, 0 failed, 41 ignored; Windows cross-check exit 0. No GPU, no scanner, no real models, no Windows window.
- 2026-12-28 (agent pool, branch `agent/j-20261228-141134-714e`) — **Capture states A1-A7** (`docs/reports/2026-12-28-capture-states.md`): seven faults of the capture / worker / job handling, each with a test seen failing on the old code. A1: a worker of another tab no longer ends the running capture (capture token, `ScanWorkerEnded { token, pass, reason }`). A2: Continue is refused while the old worker still finishes the pass (`STILL_FINISHING`, `repaint_after` keeps drawing while `pending_final` is not empty). A3: Resume is refused while a job holds the tracker, and `resume_asked` blocks frame edits between the click and the scanner's answer. A4: a frames job reports one `ResyncedAll` for all its passes, so the app is free only when every pass is in; a replaced surface clears `solid_picking`. A5: `PreviewStarted`/`PreviewFailed` carry their start's token; a late event is ignored before anything of the preview state is touched. A6: the capture's marker map is fixed in `begin_capture` (`capture_marker_map`), and the scanner's Play refuses behind the open Settings window. A7: a capture start closes tool cards and idle Track Again / Check Pass cards (Save and Export stay). Simulator only, no scanner, no Windows window; full app suite 1213 passed, 0 failed, 41 ignored, Windows cross-check exit 0 (numbers in the report).
- 2026-12-28 (agent pool, branch `agent/j-20261228-173647-b8bf`) — **Review of going on by shape fixed** (version 4 only,
  `docs/reports/2026-12-28-turntable-firm.md`, "After the review of going on by shape"): once lost, only colour brings a led pass back (a square box came
  back 90 degrees off by shape); besides the 0.02 limit a shape-only fit from an earlier pose must find its way back (a noisy
  round part passed the limit). Replayed on the original PC: the ten recordings unchanged with 0 lost, the controller passes
  the return test (0 lost with 60 of every 400 pictures without print; after 600 at a stretch the slow pass is dropped, not misplaced).
- 2026-12-28 (agent pool, branch `agent/j-20261228-153700-b422`) — **AI Object switched during a pass (F4)**
  (`docs/reports/2026-12-28-mask-switch.md`): `CaptureSegment::live_mask_switches` records the device time of
  the first frame processed in each new masking state and whether masking is on from there; the scan worker
  writes an entry only when `ai_on` changes (nothing for the first frame, marker map captures or Hybrid HD;
  the safety net's frame gets the "off" entry too, so it and `live_mask_off_from` say the same). The replay
  judges each frame by the latest switch at or before its device time (before the first switch, the opposite
  of it; an empty list changes nothing), runs a frame in an "off" stretch without a recorded gate unmasked
  exactly as after `live_mask_off_from` (a recorded gate always wins), and bounds the fill-in of a gateless
  frame in an "on" stretch to the masks and gates of its own stretch — held until the first new mask, as the
  live worker does. Eight tests, each seen failing on the old code (Track Again after switching on without a
  click had 0 of 49052 points; frames before a switch-on were held, frames after a switch-off cut with the
  stale mask). Full app suite 1228 passed, 0 failed, 41 ignored; Windows cross-check exit 0 (a deliberately
  injected error fails it, so it covers the app). Simulator and fake AI in lockstep only; no scanner, GPU or
  Windows window.
- 2026-12-28 (original PC, branch `agent/combined-1228`) — Second review of the square-box fix: "only colour brings a led pass
  back" also acted on passes with a found platter, where no colour matches reach the tracker, so one lost picture lost the
  rest (0 of 27 pictures, versions 1 to 3 all 27). It now acts only where the joint fit does; there version 4 places every
  picture as version 3. Last section of `docs/reports/2026-12-28-turntable-firm.md`, with two low points left open.
- 2026-12-28 (agent pool, branch `agent/j-20261228-085945-a4f5`) — **Part B: tool states, windows and guards**
  (`docs/reports/2026-12-28-tool-states.md`): eight reviewed faults fixed, each with a test seen failing on the old
  code first — `open_tool` drops an idle Check Pass card so a new tool's card is not hidden (B1); undo/redo and a
  history jump close Point Pairs and the Check Pass card (B2); `passes_changed` closes the tools that hold copies of
  a changed pass's points, before `drop_results` (B3); the connection pill and the workspace card close the tool
  through `close_tool`, and undo with an empty history leaves the AI run going (B4); a project picked while a result
  waits opens in its own tab instead of being dropped between `request_open` and `poll_jobs` (B5); imports held back
  by a waiting result name the decision in the status and in `tabs_blocked` (B6); Add Passes refuses while the source
  tab's capture is still draining (`scan_workers.running`, not the parked tab's `pending_final`) (B7); Align and
  Scale return `result_first()` while a result waits (B8). Full app suite 1214 passed, 0 failed, 41 ignored;
  Windows cross-check exit 0 (needed `mingw-w64` for `zstd-sys`). No scanner, no GPU, no Windows window.
- 2026-12-28 (agent pool, branch `agent/j-20261228-085945-a4f5`, run 3) — **Review fix for Part B's B3**:
  Plane Cut looks for the table again when a shown pass's points change while the tool is open
  (`PlaneCutState::points_stale`, plus a freshness check in `plane_cut_ready` for points changed while the
  job runs; the early return in `start_plane_cut_with` and the exact-count cache had kept the card on the
  old points forever, claiming to delete more points than exist). Three tests seen failing without their
  fix first; the review's B6 note (imports were never queued, the fix adds the hold) verified and kept as
  the brief prescribed. Report `docs/reports/2026-12-28-tool-states.md` "After the review". No scanner, no
  GPU, no Windows window.
- 2026-12-28 (agent pool, branch `agent/j-20261228-085945-a4f5`, run 5) — **Second-review fix:
  Plane Cut no longer searches the table back to back during a live capture**
  (`docs/reports/2026-12-28-tool-states.md`, "After the second review"): `plane_cut_ready` judged
  a table job's answer stale by point total, and a running capture's appends changed the total
  mid-job, so the follow restarted the search in the same poll (the review measured up to 69
  searches per 20 s run, 99 % busy frames). Staleness now reads `plane_cut_started`, cleared only
  by the new `plane_cut_points_replaced` — every wholesale replacement of a shown pass's points
  (`passes_changed`, and the auto-turntable switch, newly paired) — so growth never re-searches,
  a same-count replacement is caught, and the card still refreshes once at Stop. Three tests
  (two seen failing on the old code, one pinning the switch's pairing, seen failing without it).
  App suite 1220 passed, 0 failed, 41 ignored; Windows cross-check exit 0. No scanner, no GPU,
  no Windows window.
- 2026-12-28 (original PC, branch `agent/next-1229`) — Tool-state fixes joined with the capture start / stop fixes and read
  once more: three low findings fixed with tests (Find Table's plane after a discarded frame, Plane Cut's search marker shared
  by all tabs, the text for files dropped while a project opens). `docs/reports/2026-12-28-tool-states.md`, last section.
- 2026-12-28 (agent pool, branch `agent/j-20261227-220039-4565`) — **Select Points, a Clean tool to mark points by hand and
  delete them** (`docs/reports/2026-12-28-select-points.md`, open-issues §4.14 item 4, clean-step.md P6): Brush / Lasso /
  Rectangle / Piece (a click marks the connected piece, links within 1.5 mm, without the table), a drag adds and Shift+drag
  takes away, Grow / Shrink / Invert / Clear, Ctrl+Z takes back the last stroke; Front only (a shared depth-buffer front test
  over all shown targets, splat discs grown from the local spacing so the back does not shine through the sampling gaps, also
  zoomed in far; "clearly in front" carries a ~0.6 mm margin by design) or Through; the marked points or everything else go red
  through the shared removal preview with the count, Apply is one undo step, and only Everything else sets
  `PassMeta::object_set`. Geometry egui-free in `apps/scancraft/src/select.rs`, tested on synth scenes (specks before a wall,
  cup back, no shine-through at view heights down to 0.6 mm, Piece on a marker block at 6 and 3 mm gaps); speed measured
  (brush dab 1.8 ms on 2 M points, lasso 13 ms on 5 M, marks index-correct past 5.6 M); Xvfb screenshots at 1600x1000 and
  1024x700 in `docs/design/select-points/`. Not tried on a real scanner. Also on the way: the Clean preview's Per pass row
  wraps instead of ellipsizing, the Select card's Input row names the targets only, and a `cardscroll:<px>` script step
  scrolls the properties card's body (same pattern as `setupscroll`). App suite 1172 passed, Windows cross-check exit 0.
- 2026-12-28 (agent pool, branch `agent/j-20261227-220039-4565`, run 3) — **Select Points: the eight
  review findings fixed** (`docs/reports/2026-12-28-select-points.md` "After the review"): all eight
  held. The ribbon button opens the tool (a toggle); Front only gives back-facing and near-edge-on
  (>80°) points the base 0.3 mm margin only — a box's hidden side faces 10.5 % -> 1.6 % marked (the
  shared front edge), the cup's back wall 328 -> 25 visible; trade-off: a visible surface steeper
  than ~80° marks only its front edge (cup front wall 8 442 -> 6 261 of 19 683); the marks follow
  their project tab; a late stroke job is dropped when the shown targets change; Ctrl+Z during a
  stroke does not undo the project; a refused Apply keeps the card and the marks (a successful one
  closes it); double-click fits the view again (its first click still dabs); off-screen points splat
  when their disc reaches into the viewport. Nine new tests, **all nine seen failing on the unfixed
  source**. App suite 1181 passed, Windows cross-check exit 0. Not tried in a window or on a real
  scanner.
- 2026-12-29 (agent pool, branch `agent/j-20261227-220039-4565`, run 5) — **Select Points: the second
  review's two front-test findings fixed at the root** (`docs/reports/2026-12-28-select-points.md`
  "Second review"): both held, reproduced with a standalone probe of `select.rs`. Finding A (high): a
  back-facing point got the base 0.3 mm margin only, so a tilted one-sided surface seen from behind hid
  itself (144 of 6561 marked at 45° below, 81 at 30°; flipped normals 123 of 6561). Finding B (low): a
  steep front-facing surface behind an occluder was excused by its own slope margin, marked up to 10 mm
  behind a plate, invisibly red. Root cause: flat splat discs — a slanted surface's own span needs a
  slope margin, which then excuses real occluders too. Fix: discs carry their **tangent plane** (depth
  per cell follows the normal's gradient), the buffer keeps the closest splat's plane per cell, and
  phase C evaluates it at the point's exact screen position — a surface never hides itself, whichever
  side it is seen from, and the margin is the flat `FRONT_BASE_MM` 0.3 mm for every slant (`front_tolerance`
  and the facing rule deleted, `View::eye` removed). Nearly edge-on (past `GRAZE_TAN` ~80°) discs still
  splat a constant depth. Measured: sheet from below now fully marked at every angle (was 41-339 of 1681/
  6561), flipped normals 6561 of 6561, deepest marked point behind a plate 2.1-10.0 mm -> 0.20 mm (the
  first row, inside the by-design margin), steep sheet alone fully marked (was 14-87 % self-hidden).
  Placeholder normals (`[0,0,1]` on a vertical wall) still describe the wrong plane — a data problem,
  unchanged. Three new tests, all three seen failing on the unfixed source (probe running their exact
  assertions against the frozen old `select.rs`). App suite 1184 passed, Windows cross-check exit 0. Not
  tried in a window or on a real scanner.
- 2026-12-29 (branch `agent/select-layers`) — **Select Points: Front only works on real scans.** The
  flat 0.3 mm margin marked only the skin of a real surface: 94 % of a brushed surface stayed on a
  handheld Hybrid HD pass (now 19 %, 7 % after three strokes). A point now counts when the front
  point of its cell belongs to the same surface: faces alike, within the card's new Depth (0.3-10 mm,
  default 3) of its plane. Replaces the tilted discs, which also marked hidden points along
  silhouettes. Report "Third review". Not tried in the app's window.
- 2026-12-29 (branch `agent/next-1230`) — `agent/next-1229` joined with the last colour pictures at Stop and Select Points
  (Front only by layer, Depth slider). By hand: the marks' refresh (`update_select`) now sits in `ui_viewport::scene_frame`,
  a history step closes Select Points and Point Pairs alike. **Simulator limit found:** its Hybrid HD sends plain shaded IR
  pictures without projected dots and stripes, so host stereo gives poor depth and a turntable pass creeps ~20 % behind and
  is lost after ~24 pictures (read with the simulator's own depth, the same recording tracks 52 of 52 pictures). Use
  Full-field HD for turntable checks on the simulator.
  Select Points looked at in a window on a real scan: a stroke left strewn points, because the closest point of a cell is
  often a loose speck with a random normal; the rule now also asks the surface shown around the point (`in_shown_layer`).
  Steadier tests of `agent/j-20261227-214851-4cdb` joined (`docs/reports/2026-12-28-steady-tests.md`): `MockPace` lets one frame
  more through than are done, never more; count frames taken, not log rows, when the live AI can hold frames. Its own fix for
  the pictures lost at Stop is not in; `capture::LeftByWorker` does it, now also for the turntable region and tracking basis.
  Review of these changes, fixed: the surface-around rule marked the deck hidden behind pins and thin walls (what covers the
  point must now stand alone, or lie within 1.5 mm over the layer and be small); Add Passes from a tab left right after Stop missed the last colour
  pictures; the paced pause test could wait for a frame that was dropped as paused.
- 2026-12-29 (branch `agent/faint-stripes`, on `agent/next-1230`) — **Dark paint in Hybrid HD**: stripes too faint for one
  pixel are added up over a small window along the plane of the dot match, and the surface is continued into spots the dots leave
  empty, each step checked against the next stripe (`scancraft-hybrid/src/faint.rs`, `DotFill::FaintFringes`, on for new passes).
  Private controller pictures: dark paint right within 1 mm 65 -> 73 %, on two passes not used while building 42 -> 63 % and
  25 -> 69 %; bright paint and tracking pixels unchanged. Look a stripe pitch up where the pixel lands in the *right* picture and
  never weigh it by brightness (marker stickers). 14 recorded passes: same poses, controller alone 3-11 % more surface by hand,
  1-3 % on the turntable. The fill is made beside the tracking, only for stored frames that keep it (`Tracker::set_frame_fill`
  takes a closure). One frame placed wrong hung a second table over the first, because free-space carving needs measured depth and
  dark paint has none: fills are now held against each other (`fusion.rs::believable_fill`, `carve.rs::SeenPixels`; 16 412 ->
  1 158 floating mm² on that pass). The owner's laptop, the slowest machine that counts, uses 98-100 % of the pictures of whole
  recordings with 95 % under 40 of 47 ms. Report: `docs/reports/2026-12-29-faint-stripes.md`.
- 2026-12-29 (agent pool, branch `agent/j-20261229-091822-14a4`) — **The simulator sends real-looking Hybrid HD pictures**
  (`docs/reports/2026-12-29-simulator-hybrid.md`): a virtual projector fixed between the mock scanner's cameras throws a fixed random
  dot pattern and four phase-shifted stripe patterns (`crates/scancraft-driver/src/mock/mock_hybrid.rs`); both cameras see the same dot
  and stripe on the same point, with the real pictures' black level (17 grey) and lit modulation (~17 grey, `docs/protocol/hybrid.md` §3),
  deterministic per-frame light noise, and no pattern in the projector's shadow. `MockMotion::hybrid_fringe_gap_ms` lets the stripes show
  the scene N ms before the dots (off by default). Recordings keep the stripes (record version 2; version 1 still opens). Measured: depth
  from the pictures vs the simulator's own depth 85.9/89.1/86.4 % filled, median 0.10/0.05/0.11 mm on the turntable/handheld/desk scenes
  (old pictures 8.7/19.9/5.8 %); a full turntable turn in Hybrid HD tracks 181 of 181 pictures with the turn within 0.03 % of the truth,
  Feature and Color alike (old: 23 of 181, 158 lost); every other mode bit-identical (pinned per-mode hashes from the base code); draw
  time 1.02-1.06x the old (limit 1.6x, the two camera passes render concurrently). New tests in `scancraft-driver` and
  `crates/scancraft-pipeline/tests/mock_hybrid.rs`, the public-API ones verified to fail on the old pictures in a base worktree; all
  existing Hybrid HD app/pipeline tests pass unchanged. Deviation from the brief, with numbers in the report: the stripe swing is tuned
  to the real pictures' ~17 grey, not the brief's ~6 grey (6 grey leaves 0.28 mm median depth error, above the 0.15 mm target).
- 2026-12-29 (agent pool, branch `agent/j-20261229-091822-14a4`, run 3) — Review fixes for the simulator Hybrid HD pictures
  (`docs/reports/2026-12-29-simulator-hybrid.md`, section "After the review"). The low finding held and is now stated: goal (a) depends
  on the near-absent +/-0.2 grey light noise (`NOISE_GREY`), re-measured — a static scene's next frame changes only ~5 % of pixels, each
  by one grey of rounding, and the accuracy targets already fail on the desk scene at +/-0.5 grey and on turntable and desk at +/-1, so
  the noise was not raised (the real scanner's noise level is not recorded anywhere); the dependency is in the report and the
  `NOISE_GREY` comment. The old-recording test now builds the real version-1 layout (both dot images + IMU, flags 0x07, as the base code
  wrote) and catches a dropped right dot image where the old test was blind (mutation proof in the report). The record-size/replay-memory
  note (3.75 MiB per Hybrid HD frame, whole-session read in the simulator replay) and the sticker-smoothing note (no valid Hybrid HD +
  Marker mode) are checked and documented, not changed. Driver 81+1, pipeline mock_hybrid 5 passed, Windows cross-check exit 0; no
  rendering behaviour changed.
- 2026-12-30 (Docker cloud job and original laptop, branch `agent/align-honest`, not merged) — **Align: a half turn that reads
  Good** (`docs/reports/2026-12-29-align-honest.md`). New sweep `scancraft-align` example `align_honest` (small parts with one
  end missing per pass, pairs and Align All, compared case by case). A rival that is Good itself and fits the shared surface as
  closely as the best placement now makes the result ambiguous below the 0.7 ratio; between two turns of one face, openings
  settle it only by number. 960 cases: wrong and Good 16 -> 10, right and Good 203 -> 201, +0.5 % time; on unseen cases only 1 of
  9 wrong ones is caught, because the right placement is mostly not among the candidates (open-issues §2.10).
- 2026-12-30 (Docker cloud job and original laptop, branch `agent/mesh-pits`, not merged) — **Pits on flat faces in Reconstruct**
  (`docs/reports/2026-12-29-mesh-pits.md`). New plain-plate scenes `own_ff_flat` / `_quiet` / `_fine` with ScanCraft's own
  Full-field noise and the tool `synth_pits` (counts pits and rim fringe, re-meshes with a step off). Cause of the pits:
  `Field::free_space` took small clusters of tilted points 0.5-2.5 mm behind a flat face for the wall of a hole. Now such a point
  does not count when the sheet carries on in front of it (`Field::sheet_goes_on`: three points in a disk of 2.1 spacings, after a
  review found that a first, shorter version missed half of the strays): `own_ff_flat_fine` 4 -> 0 pits over 0.4 mm,
  `own_ff_box_fine` 34 -> 7, `perforated_grille` keeps its 258 probes; 20 of 3,213 evaluation numbers worse, most of them a little.
  Private Full-field scans: two rough ones 31 -> 19 and 32 -> 21 pits, open edges halved; one with little noise 35 -> 34; laser
  scans almost unchanged. So the pits are partly fixed.
  Most of what stays is skin that curls under at open rims (26 of 34 on the scan with little noise), not pits.
  Open: the fringe at open rims (the 1.5-spacing band past the last points; trimming it costs scanned surface) and pits at the
  foot of steps and bosses.
- 2026-12-30 (original laptop, branch `agent/mesh-rims` on top of `agent/mesh-pits`, not merged) — **Curled skin at open
  rims in Reconstruct** (`docs/reports/2026-12-30-mesh-rims.md`). Most of the "pits" left on the Full-field scans were mesh that turns
  round past the last points of an open rim and runs back under the sheet. `SurfaceConfig::peel_rims`
  (`implicit.rs::peel_curled_rims`; on, in the app with Suppress scan artefacts) cuts it off from the rim inwards. Twelve
  real scans: patches facing away from the scan 259 -> 119, scanned surface without mesh 2390 -> 2379 mm², loose pieces 58 -> 95;
  56 scenes: invented surface 1785 -> 1189 mm², 35 of 3,213 numbers worse, Make Solid unchanged. Learned: ask the points as they
  came in (filtered points with refitted normals cost scanned surface at holes), and do not drop pieces the cut leaves by their
  share of the largest. Review: 9 findings, 8 fixed; open: Fill Holes closes the border of loose pieces (open-issues 2.11).
- 2026-12-30 (original laptop, branch `agent/feature-lamp`, not merged, tried over USB) — **White lamp in Hybrid HD +
  Feature with Record colour** (owner's decision). Its pictures were nearly black in a dim room (6-12 of 255 against 82-126 with
  Color), so Check Pass found no colour matches between turns. The start is now Color's, message for message, on both links; without
  Record colour nothing changed, and of the 364 pinned command sections only the four Feature + colour starts differ. A colour
  camera that delivers nothing ends a Color start as before; a Feature scan goes on without pictures. Live over USB (still scene): pictures 62 -> 109 of 255, IR
  brightness, points and tracking unchanged, lamp off again after Stop. Open: Wi-Fi.
- 2026-12-30 (original laptop, branch `agent/feature-pictures`, on top of `agent/feature-lamp`, not merged) — **Feature turntable
  scans with Record colour read the turn from their pictures** (owner's decision, `docs/reports/2026-12-30-feature-pictures.md`).
  Hybrid HD + Feature + Record colour on a turntable runs the joint fit of a Color pass (`feature_with_pictures`) and records
  `colour_geometry_version`; old passes replay as they ran. Today's controller scan (cut at 370 mm) had slid 37 and 50 degrees unnoticed: now
  2,524 of 2,528 frames, no slip, Check Pass closes the turn. December's five lit scans tracked as Feature give Color's poses,
  the five dark ones their old poses, to the last digit. Track Again has a switch for Feature, Use the colour pictures. By hand, in Full-field HD and without Record colour the shape alone, as
  before. Not tried live.
- 2026-12-24/25 (agent pool, branch `agent/j-20261224-175000-b1eb`, simulator only) — **After-stop loop closure (`close_pass`) + review fixes** (`docs/reports/2026-12-24-close-turn.md`, review in §9): added `scancraft_refine::closure` (joint print+surface pair poses, per-view still-background stripping, shifted + cross-view rival check expanding to all loops on a sampled rival hit, `graph::solve` with firm consecutive same-session live steps at `live_step_sigma_mm = 0.1` mm, `min(4, loops)` hold-out folds + `single_overlap_drift` bound when no multi-turn cross-check exists, bit-exact 1 vs 6 threads), `--replay-pass --after-pass` (passed via `cli.after_pass`), and `examples/close_pass`. On 24 simulator scenes: `SC3` 0.86 -> 0.25 mm / 1.41° -> 0.27° p95, `HH_PRINT` 1.65 -> 0.55 mm p95 (3.0×), `SC2` and all 11 tracked repeat scenes (68–156 kf) bit-for-bit unchanged, 0/77 loops > 1°/2 mm, 600 stored frames in 0.81 s (+59.0 MB); all 14 rule ablations verified; reviewer's 3 centred printed vases improve 1.5×–2.5× (anchored and best-rigid), `RND_08` stays `AlreadyFits`, repeated `ap_random_20` (9/20 `Corrected`, 0/162 bad loops) and fresh `ap_random_fresh_20` (7/20 `Corrected`, 0/160 bad loops) have 0 regressions. Next: real POP 4 recordings and app UI wiring (`refine_pass` then `close_pass`).
- 2026-12-30 (agent pool, branch `agent/l-20261230-094943-b559d87c8733`) — **Turntable passes without a found region leave out what stands still** (`crates/scancraft-slam/src/still.rs`, on for new Color/Feature passes in Hybrid HD and Full-field HD, a check box in Scan): only what is fused, shown and saved, tracking is the same to the last digit. Simulator, Color: background 84 -> 15-24 % (Hybrid HD), 94 -> 10-14 % (Full-field HD) while the tracker holds a whole turn, no part point taken. Feature follows the still things in the simulator, so the rule does nothing there. No real recording was used. Report: `docs/reports/2026-12-30-still-crop.md`.
- 2026-12-29 (agent pool, branch `agent/j-20261229-223939-fded`) — **Select Points repairs: Flatten, Smooth, Fill Gap**
  (`docs/reports/2026-12-29-repair-points.md`): the marked points move onto a fitted plane or cylinder (Auto suggests; a fit that does
  not hold is refused with a sentence with numbers), the noise comes out along the normals (one strength; no shrink on a cylinder, no
  step at the marked area's edge, a real step inside stays), and a gap inside the marks fills with points that continue the surroundings
  at their spacing, with normals and colour (confidence 0.0, saved with the pass, dropped from the alignment input). Each action is a
  preview first (marks orange by distance, filled teal; the view switches to vertex colours while such a preview shows), then Apply as
  one undo step; unmarked points stay bit for bit the same; clouds without normals get them estimated near the marks. Fixed: the brush
  size is kept for the session, "Rectangle" is not cut off in the mode row, the tool stays open with an empty selection after Apply.
  Measured on synthetic patches: smooth 0.05→0.017 / 0.15→0.046 mm RMS (border like inside), fill within 0.02 mm of the truth, 200 k
  marked points preview in under a second on 5 M points. Simulator and synthetic only; not tried on a real scanner. Open: filled points
  show teal in every preview but not while the tool sits idle with a repair action and no marks.
- 2026-12-30 (agent pool, branch `agent/j-20261229-223939-fded`, run 3) — **Review fixes for the Select Points repair**
  (`docs/reports/2026-12-29-repair-points.md`, section "After the review"): all six findings of the independent review held and are
  fixed, each with a regression test seen failing without the fix. Fill Gap now reads a reference surface (one robust quadric over the
  marks) for its raster occupancy, so a back face, table or opposite wall behind the gap no longer refuses or cuts the fill, and uneven
  points no longer join false gap cells into minutes-long components that added points beside the gap; a step across the gap is refused
  (per-line height differences vote on two levels, and the shape check tries the quadric before the cubic with a tighter guard); the line
  rule asks 4 of 8 axes so the air beside an inner corner stays empty; clouds without real normals are framed by their marked positions'
  covariance instead of trusting mixed-sign estimated normals (genuinely two-faced markings are still refused by height); and filled
  points stay teal while the Select Points tool is open, also right after Apply cleared the marks (`SelectState::teal`, drawn as a
  fallback beside the proposal layer, vertex shading while it shows). Known limits (steps under ~0.3 mm, slot gaps over ~10 mm at the
  default widest, walls thinner than the height tolerance) are stated in the report. Full workspace suite and the Windows cross-check
  green; simulator and synthetic only, no real scanner or window.
- 2026-12-30 (laptop, branch `agent/still-earlier`) — **What stands still is left out earlier in the turn, and more safely**
  (`docs/reports/2026-12-30-still-crop.md`, sections 1, 6 and 7). A review of the rule found four ways to lose surface of the part
  (black dishes, drift over several turns, slipped poses, an arm over a low thing). The proofs from poses are gone: only the axis comes
  from the poses, and what decides is seen in front of the scanner (a surface that stays at one place though its normal points along the
  turn, or that is flat, in two separate stretches of 40 degrees). It acts from 240 degrees of tracked turn on. 1,000 random made-up passes
  and the real recordings lose no point of the part; most of the surroundings go in all but the badly tracked ones. The live view gets
  points back when the limit widens; Isolate Object's labels know the switch. No live scan with it yet.
- 2026-12-30 (agent pool, branch `agent/j-20261229-223954-8b0f`) — **Still-background notice for turntable Color/Feature
  Full-field HD passes** (open-issues 4.29, `docs/reports/2026-12-29-still-background.md`): pictures that change steadily
  while the moving matches have no depth in the scan's range and the scanner's pose does not explain them (proven only
  through matches with measured in-range depth) end as lost, nothing more is fused, the keyframes fused since the last
  honest interval are discarded (restorable in the Browser), and the user gets one plain sentence with the distance when
  known. Simulator: far-box tracked-wrong 419 -> 57, near-vase 152 -> 22 (3 seeds); 25 honest rows and all 39
  tracking-benchmark cases identical with the notice off and on; 0.25-0.98 ms/frame. Hybrid HD deliberately not covered
  (identical signatures, measured); one near-vase Color seed missed; no live scanner check.
- 2026-12-30 (agent pool, branch `agent/j-20261229-223954-8b0f`, review fixes) — **Still-background notice: the review's
  findings fixed** (report "After the review"): the release after a too-near alarm restarts the turntable region search
  and the pose estimator when nothing was kept, so the pass scans the part that came back into range (was: it idled
  silently, the region cutting it away); the sampling gap stays short when half or fewer of the reference's features
  still match, so fast turns and turns after a still start are noticed; Track Again's answer names the frames the notice
  held and the keyframes it took out, and the card no longer calls them "frames you discarded"; the honest-scene test
  now runs without the seeded missing frames and checks its baselines track right (25 rows, zero alarms, 8 right
  baselines, 17 wrong-but-identical). Hybrid HD stays gated off (with the gate lifted, honest Hybrid scenes
  false-alarmed 16 of 44 rows). Verification: pipeline+slam suites exit 0, app suite 1315 passed / 0 failed, Windows
  cross-check exit 0, cost 0.27 / 0.89 ms/f, and the tracking benchmark off against on actually run this session
  (full set, seed 1, 39 cases: identical quality numbers — the earlier session line's claim is now backed by a run).
  Open: the far vase at 4 deg after a still start on some seeds (walker heuristic misfire), a steadily scrolling
  background behind a still part alarms (documented limit), no live scanner check.
- 2026-12-30 (agent pool, branch `agent/j-20261229-223954-8b0f`, second-review fixes) — **Still-background notice:
  the second review's five findings checked, one fixed, the rest answered with measurements** (report "Second
  review"). Fixed: the release that restarts the world frame now voids the ended frame's colour keyframes (pipeline
  resets the recorder, worker/app/replay clear the pass's copies; pipeline + app tests, mutation-proven) — before, a
  stale keyframe skipped the first in-range colour frames and was projected onto the new model on Stop. Test quality:
  `honest_scenes_stay_quiet` classifies baselines (6 clean / 1 lagging / 17 broken of 24 Full-field HD rows, zero
  alarms, zero changed; the gated-off Hybrid row no longer counts) and the fast-turn near-scene bound is per-case
  (noticed / zero wrong / the pinned near-vase seed-1 miss at 14). Answered with measurements, not changed: the Hybrid
  HD gate stays — the first review answer's defences were wrong (the 2026-12-15 recordings were Hybrid HD; host stereo
  sees plain parts, ~81 % valid depth pixels) and are corrected, but with the gate lifted the held path passes no depth
  image for Hybrid HD (no release possible) and the alarming matches are rim/occlusion-edge pixels; ~40 honest Hybrid
  rows measured, alarms only on already-broken baselines (this corrects the previous entry's "16 of 44 false-alarmed").
  The turntable-volume fix for the scrolling-background alarm measured unsafe (region probe) and was not implemented; a
  descriptor-stability gate for the far-vase walker miss was refuted (22/25 and 31/34 chained descriptors) and reverted.
  Verification: pipeline+slam exit 0 (531 passed), app suite exit 0 (1316 passed / 0 failed), Windows cross-check exit
  0. Open: Hybrid HD enablement (needs the held path to get the host-stereo depth image + a neighbourhood-aware blind
  test), the far-vase still-then-4-deg and near-vase seed-1 misses (two distinct causes), the scrolling-background
  alarm, no live scanner check.
- 2026-12-31 (agent pool, branch `agent/l-20261230-203655-22b961fcb305`, simulator only) — **The still-background notice covers Hybrid HD**
  with Color, and with Feature when colour is recorded (`docs/reports/2026-12-31-background-notice-hybrid.md`, open-issues 4.29). Merges
  `agent/j-20261229-223954-8b0f`. Two proofs: the print on the part turns about one axis and the poses stay behind
  (`crates/scancraft-pipeline/src/picture_turn.rs`), or the pictures move where nothing is measured while the poses stand still. The frames since
  the last proof go out with their pictures (restorable); nothing is fused until the poses are proven again; a pass with nothing left starts over
  on trial by itself (`Follows` in the pipeline). Learned: Hybrid HD must not be *held* like Full-field HD — with faint print a hold never
  releases, a trial does; any large disagreement during a trial has to drop it, not only poses that lag. Sessions record the notice,
  older ones replay without it. Open: the two bad controller scans and the ten good ones have to be replayed with it.
- 2026-12-31 (cloud and pool agents, joined and checked on the laptop, branch `agent/next-0102`) — **A turntable scan says when the
  scanner is too near or too far** (`docs/reports/2026-12-31-distance-hint.md`): from the axis and the part's reach at every height the
  tracker works out how near and how far the part comes in front of the scanner (depth is Y in the scanner's frame), and the view, the
  status bar and the capture record say "Move the scanner about N cm back / nearer"; it goes when the scanner has moved. On the real
  recordings it speaks 15 s into the one that stood too near and never in the other eleven. **Still-things rule:** the nine findings of
  its second review fixed (`docs/reports/2026-12-30-still-crop.md`, sections 8 and 9). **Joined review:** five faults fixed (live view
  not uploaded again after points went, log rows of a tracked-again pass in `--check-stored`, pictures of a Color pass tracked again as
  Feature, Continue Pass status, late colours in Select Points). Also: Fill Holes keeps the largest opening of every separate piece,
  Check Pass labels fit, deleting a pass or the mesh is an unsaved change, a click the AI could not use is forgotten. Nothing live yet.
- 2026-12-31 (agent pool, branch `agent/j-20261231-044839-62b1`) — **Still-background notice: all 15 findings of the
  three joined reviews fixed** (`docs/reports/2026-12-31-notice-fixes.md`, "After the joined review" in
  `docs/reports/2026-12-31-background-notice-hybrid.md`). POP 4 camera rig (`640x512 fx 742` depth, `1280x1024 fx 1565`
  colour) added to the notice tests; `DepthView::new` colour patch fits the projection (22.5 % -> 100.0 % coverage) and
  `Picture::pixel_scale()` scales pixel-space thresholds with focal length, recovering `far-vase 4 deg`,
  `near-vase` still-then-4deg, `near-box` still-then-4deg s1, and Hybrid HD `a_faint_part_among_still_things` while
  keeping all good scenes at 0 alarms / 0 changed (25/25 `honest_scenes_stay_quiet`, 12/12 right in
  `honest_hybrid_scenes_stay_quiet`, 10/10 in `still_hybrid`; 0.503 / 1.123 ms/f on 1280x1024). Fixed: Full-field HD
  `Alarm` with `!kept` voids colour pictures immediately + Continue Pass clears stale pictures on an empty tracker;
  Hybrid `Agrees{proven}` and `InStep` clear `pending_keyframes`/`run`, and `Stands` preserves passes that already
  turned >= 20 deg; `LeftByWorker::give` replaces only the current session's pictures when a colour recorder ran;
  `ColorTracker::forget_from` + `ColorPoseEstimator::map_lost` preserve kept colour maps (round-vase recovery 0.49 deg
  worst); `TurntableFilter::restart_region_search` resets `registration_limit_mm` and re-arms `split_distant_layer`;
  `refresh_finished_pass` handles late-dropped trials; `pass.layer.retain` bumps generation; `app.rs`/`replay.rs` scope
  picture drops/voids to `pictures_before..`; toast omits Restore when nothing kept; `Tracker::world_start_keyframe_id`
  prevents restoring pre-`start_over` frames; `observe_held` grows baseline up to 3 s for slow/small parts; `worker.rs`
  drains still-background on pause/`track_only`; `NoticeDiscards` wired into app/tabs/history undo; `replay.rs` drops
  unproven trials at pauses. Verification: workspace check clean, 631 passed across pipeline/color/slam (only the known
  red `handheld_printed_table...` test), 133 passed / 0 failed across touched app modules (`--test-threads 1`). Still
  open: replay on the real recordings / live scanner.
