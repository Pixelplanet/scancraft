# ScanCraft status: what is done, what is open (2026-12-06)

One page to plan from. It summarises the state of `dev` at `7d77127` (2026-12-06), area by area,
then lists the open work grouped by what it needs. Every line points to the document that has the
evidence; where this page and an older note disagree, check the dated report it names.

Sources: [HANDOFF.md](HANDOFF.md), [open-issues.md](open-issues.md),
[architecture/scan-modes.md](architecture/scan-modes.md),
[architecture/usb-transport.md](architecture/usb-transport.md), the capture note
[protocol/captures/2026-12-04-usb-modes.md](protocol/captures/2026-12-04-usb-modes.md) and the
reports in [reports/](reports/).

**Branches.** Everything finished is merged into `dev`; no `agent/*` branch has unmerged work
(2026-12-06). `main` is 132 commits behind `dev` (its head is from 2026-12-03); moving `dev` to `main` needs a test build and the user's OK (AGENTS.md).

**Tests.** Workspace 1107 passed, 0 failed, 28 ignored (2026-12-06, Windows, release). The ignored
tests need data or hardware: the real-scan alignment tests (`real_data`, `real_data_trim`, all
pass on `revo-shell-v1`), live SAM 2.1, synthetic-scene sweeps.

## 1. Done, by area

### 1.1 Scanner driver: Revopoint POP 4 over Wi-Fi

- Discovery, calibration, one start/stop sequence for every mode, raw-stream recording,
  recovery of a hung media server (`sync` + `reboot` through the control shell, 35 s).
  [protocol/device-internals.md](protocol/device-internals.md).
- Every valid light source × tracking combination runs **on a static scene** on firmware
  v5.3.99: Full-field HD (Feature, Marker, Global Marker, Color), VCSEL Rapid and Hybrid HD
  (Feature, Color), Cross Lines (Marker, Global Marker, Color), Single Line (Marker, Global
  Marker). Exposure and gain work. [scan-modes.md](architecture/scan-modes.md) §3.
- Host-side depth: coarse-to-fine stereo (VCSEL ~10 fps, Hybrid ~8 fps), laser-line
  triangulation with planes calibrated once per scanner (17 of 30 cross planes so far).

### 1.2 Scanner driver: POP 4 over USB (Windows, inbox drivers)

- Phases 0-3 of [usb-transport.md](architecture/usb-transport.md): control through the UVC
  extension unit, calibration over the file channel, Media Foundation binding, USB discovery,
  connect, preview and scan on one connection, recording and exact replay. A scripted app run
  over USB worked (find, connect, preview, scan, save, replay).
- Per mode ([capture note](protocol/captures/2026-12-04-usb-modes.md) §2-3, §6-8):

  | Mode over USB | State |
  | --- | --- |
  | Full-field HD + Feature / Marker / Color | works, 12.2-14.6 fps (Wi-Fi 6.5) |
  | Hybrid HD + Feature / Color | works, ~10.6 fps (Wi-Fi ~8) |
  | Colour (RGB camera) | works next to a depth stream, pairs like Wi-Fi |
  | Cross Lines + Marker | tracks on a static scene (markers found between the lines, fill LED 120) |
  | Single Line + Marker | tracks on a static scene since 2026-12-06 (pose guard; 674 fixed poses, max 1.1 mm off) |
  | Cross Lines + Color | frames and colour arrive; host-side tracking fix found offline (sparse frames with a fixed pose), not re-run live |
  | VCSEL Rapid | frames at ~2.3 fps in another layout; not enabled |

- The phase 3 review's 3 medium findings and most low ones are fixed (reopen pause, stable
  connect order, `connect:<text>`, disconnect + quit waits, stop waits for the reader, a silent
  or unplugged source ends the stream after 30 s and the app says so, script read-back before
  `sh`). [usb-app-review-fixes](reports/2026-12-04-usb-app-review-fixes.md), capture note §5.

### 1.3 Tracking and fusion (`scancraft-slam`, `scancraft-markers`, `scancraft-pipeline`)

- Point-to-plane ICP against a voxel/surfel world model, keyframes, relocalisation, visibility
  check against points placed wrongly; marker tracker (constellation, global marker map, pose
  guard against far poses); dot tracker for Cross Lines + Color; sparse laser-line frames with a
  fixed pose are fused.
- Kabsch: one exact solver for every caller since 2026-12-06 (three points used to come out up to
  ~80° off). [open-issues.md](open-issues.md) §4.3.

### 1.4 Capture records and replay

- Every real-scanner pass keeps its raw streams, `capture.json`, `tracking.csv`, calibration
  (serial blanked); `--replay-pass` reproduces the live poses to < 0.0001 mm; crash leftovers are
  offered at the next start. [open-issues.md](open-issues.md) §4.2,
  [scan-sessions.md](architecture/scan-sessions.md) §8.

### 1.5 Projects and files

- `.scancraft` folders and `.scancraftz` bundles, project tabs, locks for shared folders, crash
  recovery, single instance, Save / Discard / Cancel on close, Undo/Redo with a history timeline.
  [open-issues.md](open-issues.md) §3.1, §3.3, §4.1.
- Import PLY/OBJ/STL (with Revo's `marker_framework.mkf` beside it), export points and meshes.

### 1.6 Clean

- Plane Cut (table found automatically, handles, red preview, safety net against cutting the
  body), automatic object isolation, Crop Box, Remove Strays / Outliers, Downsample, "object set
  by you" kept. [architecture/clean-step.md](architecture/clean-step.md),
  [open-issues.md](open-issues.md) §2.6.

### 1.7 Align

- Feature-based global alignment (FPFH + RANSAC + point-to-plane), Align All as a pose graph,
  joint refinement, symmetric alternatives and an ambiguity flag, weakly held placements flagged
  and re-fitted, marker alignment, point pairs, Orient (Auto Orient, datums, scale from lengths).
  Real shell scans: 0.18-0.63 mm from Revo's marker fit. [open-issues.md](open-issues.md) §2.8-2.9.

### 1.8 Mesh

- Reconstruct (implicit surface, keeps fine relief, suppresses laser lattices), Make Solid
  (watertight solid, marker sites filled following the curvature, offset/tilt correction between
  passes, Keep Open places, optional Close tunnels), Fill Holes with a hole picker.
  [open-issues.md](open-issues.md) §2.3-2.9.

### 1.9 AI

- SAM 2.1 segmentation on ONNX Runtime + DirectML (fast 512 px variant for iGPUs), post-scan AI
  Segment tool, live AI mask in the Scan stage with gating, model install with consent.
  [open-issues.md](open-issues.md) §3.4, §4.6; MCP agent tool catalogue is a design only (§4.4).

### 1.10 App, packaging, tooling

- UI kit with one button rule and wording glossary, four UI cleanup rounds.
- Windows: Inno Setup installer, icons, file types, no console, Setup can close a running app.
  Linux tarball and Windows build cross-compiled in the agent pool (`packaging/cross/README.md`).
- Synthetic scenes with exact truth (`scancraft-synth`), `tools/eval/run.sh` + `compare.py`,
  shared real test set `revo-shell-v1` (`testdata/README.md`).
- Guide and conformance kit for adding another scanner (`guides/adding-a-scanner.md`).

## 2. Open work

Grouped by what it needs, because that decides how it can be scheduled: group A only with the
POP 4 at hand, B by agents without hardware, C waits for a user decision, D is planned but not
started.

### A. Needs the scanner (field tests and device work)

1. **Scans with a moving scanner**: the main gap. Only Full-field HD + Feature/Marker was ever
   tried handheld, on the old firmware. Order in [HANDOFF.md](HANDOFF.md) §5: Full-field HD,
   then VCSEL / Hybrid, then Cross / Single Line + Marker, then Color tracking; over Wi-Fi and USB.
   Needs B1 first for analysing the recordings.
2. **USB robustness:** plug / unplug while the app runs (the 30 s give-up path is untested live);
   the extension unit that dies until a power cycle (`0x800703E3`) after some laser starts, cause
   open (capture note §6); USB restart works since 2026-12-06 (`sync; reboot` over the USB shell,
   app: Restart Scanner), not yet tried as recovery of a hung media server.
3. **USB modes still to check live:** Cross Lines + Color with the tracking fix, VCSEL over USB
   (layout and rate), a flat-target accuracy check, the transport shown in the device list in a
   window.
4. **Laser lines:** a full plane calibration (17 of 30 cross planes) or decoding the factory model
   `metroExtra.bin` ([protocol/laser.md](protocol/laser.md) §4); the app does not say when
   calibration runs or is refused; Cross Lines + Color's dot pose is in the red-rectified frame and
   the lines in the blue one, which must be converted for a moving scan (capture note §6).
5. **Single Line + Marker map drift** with only 5-6 markers (up to 2.6 mm on `default120`).
6. **IMU** is off on firmware v5.3.99; tracking has no motion prior.
7. **Presets** Face, Shiny, Outdoor untested.
8. **Live AI mask** with a real SAM 2.1 model, GPU and scanner (only a scripted fake so far).

### B. Code work that needs no scanner

1. **Replay of every mode through the pipeline:** `pipeline_replay` covers Full-field only;
   VCSEL, Hybrid and laser recordings cannot yet be replayed through the app pipeline
   ([HANDOFF.md](HANDOFF.md) §6). Prerequisite for A1.
2. **USB code items:** an automated test of the USB stream lifecycle; the laser-mode tracker shows
   "Tracking" when no fixed pose comes; the remaining low review findings
   ([phase 3 review](reports/2026-12-03-usb-phase3-review.md)).
3. **Make Solid:** thin rim handles (genus 10 on the real shell, 4 with Close tunnels); bracket
   screw holes closed by the Poisson solve. [open-issues.md](open-issues.md) §2.9 item 2.
4. **Reconstruct:** laser-lattice suppression depends on the support radius; a few marker sites
   remain (M36, M43, S2-M44, S2-M12). §2.4.
5. **Alignment:** turned-over plates (no offered alternative is right), a wrong member scoring
   Fair can pull a neighbour, the fixed 1.2 mm re-fit limit. §2.8 item 2, §2.9 item 1.
6. **Isolation:** plates on a table, table-less bases, floating clutter within the join gap.
   §2.5, §2.9 item 4.
7. **Capture records:** the live AI mask is not recorded (replay of such a session differs),
   parameters per processing step, replay of a pass in the window. §4.2, §3.4.
8. **UI residues** (§3.5): fixed and Windows-verified on `agent/ui-residues`
   ([ui-round-4](reports/2026-12-03-ui-round-4.md),
   [ui-residues-flaky](reports/2026-12-06-ui-residues-flaky.md)); only the `220 pt` single-tab width
   cap (`ui_shell.rs:130`) waits for a user decision on whether to expand when the tab strip has
   room.
9. **Project files:** lazy bundle extraction, Settings window, Take Over when saving, Explorer
   thumbnail, real double-click test of the file association. §4.1.
10. **Mesher memory** grows with points × up to 216 corners (accepted by the user for now). §1.5.
11. **Windows checks not run by hand:** installer's AI-model download task, double-click of a
    project file. §4.6, §4.1.

### C. Waiting for a user decision

1. **Make Solid's Close tunnels** stays off by default (decided 2026-12-03); revisit only with a
   way to tell invented tunnels from real one-sided holes.
2. **Scanner Wi-Fi mode** (own access point or join a network): built 2026-12-06 on
   `agent/wifi-modes` (Connect stage → Scanner Wi-Fi; [protocol/wifi-modes.md](protocol/wifi-modes.md)
   §3), live switch over USB checked; merged into `dev` 2026-12-06. Open: Apply + restart from the window. [open-issues.md](open-issues.md) §4.8.
3. **AI agent (MCP) tools:** design exists; building it waits for the user. §4.4.
4. **Merge `dev` into `main`** and a new release after a test build.

### D. Planned, not started

1. **Mesh edit tools / brush-painted areas before Make Solid** (waits for the user's go). §4.7.
2. **Global Marker two-step workflow** (scan the marker frame, then the object) and a marker
   library; only the first phase runs. [scan-modes.md](architecture/scan-modes.md) §4.
3. **Auto Turntable** (Bluetooth) light source.
4. **A second scanner driver** using the bring-up guide.
