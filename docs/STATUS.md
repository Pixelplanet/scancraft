# ScanCraft status: what is done, what is open (2026-12-17, release 0.4.0)

One page to plan from. It summarises the state of `agent/release-prep` at `41584a3` (2026-12-17,
the head for release 0.4.0), area by area, then lists the open work grouped by what it needs. Every line points to the document that has the
evidence; where this page and an older note disagree, check the dated report it names.

Sources: [HANDOFF.md](HANDOFF.md), [open-issues.md](open-issues.md),
[architecture/scan-modes.md](architecture/scan-modes.md),
[architecture/usb-transport.md](architecture/usb-transport.md), the capture note
[protocol/captures/2026-12-04-usb-modes.md](protocol/captures/2026-12-04-usb-modes.md) and the
reports in [reports/](reports/).

**Branches.** The release head is `agent/release-prep` (built on the integration branch
`agent/integ-1216`); it is 541 commits ahead of `main` (head from 2026-12-03). Moving it to `main`
and tagging `v0.4.0` needs the owner's tests and OK ([releases/CHECKLIST.md](releases/CHECKLIST.md),
[releases/v0.4.0.md](releases/v0.4.0.md), a draft with `[check]` marks).

**Tests.** Last full workspace count: 1107 passed, 0 failed, 28 ignored (2026-12-06, Windows,
release). On the release branch only parts were run, on the preview-race fix just before the merge
(`92a592c`, without the line-piece default change `7df9b72`): app 681 passed, 0 failed, 28
ignored, `scancraft-driver` 63, `scancraft-driver-revopoint` 189 passed, 2 ignored (Linux,
[preview-capture-race](reports/2026-12-16-preview-capture-race.md)); simulator timing tests can
time out under heavy load, and one turntable test also timed out when run alone
([capture-stop-flake](reports/2026-12-16-capture-stop-flake.md)).
The release gate runs the whole workspace on Windows (checklist item 3). The ignored tests need
data or hardware: the real-scan alignment tests (`real_data`, `real_data_trim`, all pass on
`revo-shell-v1`), live SAM 2.1, synthetic-scene sweeps.

## 1. Done, by area

### 1.1 Scanner driver: Revopoint POP 4 over Wi-Fi

- Discovery, calibration, one start/stop sequence for every mode, raw-stream recording,
  recovery of a hung media server (`sync` + `reboot` through the control shell, 35 s).
  [protocol/device-internals.md](protocol/device-internals.md).
- Every valid light source × tracking combination runs **on a static scene** on firmware
  v5.3.99: Full-field HD (Feature, Marker, Global Marker, Color), VCSEL Rapid and Hybrid HD
  (Feature, Color), Cross Lines (Marker, Global Marker, Color), Single Line (Marker, Global
  Marker). Exposure and gain work. [scan-modes.md](architecture/scan-modes.md) §3.
- Host-side depth: coarse-to-fine stereo (VCSEL ~10 fps, Hybrid ~12 fps over Wi-Fi on the
  2026-12-07 run), laser-line triangulation. Cross Lines pairs its lines through the scanner's
  factory model `metroExtra.bin` (decoded 2026-12-10, default since 2026-12-09, no calibration;
  replays only); without it the full cross fan is calibrated from markers (2026-12-08).

### 1.2 Scanner driver: POP 4 over USB (Windows, inbox drivers)

- Phases 0-3 of [usb-transport.md](architecture/usb-transport.md): control through the UVC
  extension unit, calibration over the file channel, Media Foundation binding, USB discovery,
  connect, preview and scan on one connection, recording and exact replay. A scripted app run
  over USB worked (find, connect, preview, scan, save, replay).
- **Shell commands go over the HID interface since 2026-12-07**, as Revo Scan sends them to a
  POP 4 (it never uses extension-unit selector 7 for this model). Over selector 7 about one laser
  start in four wedged the extension unit until a power cycle; over HID 12 of 12 repeated laser
  runs and ~30 starts in all were clean.
  [HID capture note](protocol/captures/2026-12-07-usb-hid-commands.md).
- Per mode ([capture note](protocol/captures/2026-12-04-usb-modes.md) §2-3, §6-8; app runs on a
  rotating turntable in the HID note §7):

  | Mode over USB | State |
  | --- | --- |
  | Full-field HD + Feature / Marker / Color | works, 12.2-14.6 fps (Wi-Fi on v5.3.99: 12.5-14.0) |
  | Hybrid HD + Feature / Color | works, ~10.6 fps processed (Wi-Fi ~11-12 on the 2026-12-07 run) |
  | Colour (RGB camera) | works next to a depth stream, pairs like Wi-Fi |
  | Cross Lines + Marker / Global Marker | offered; app runs on a rotating turntable 98-99 % tracked, poses follow the rotation. Those runs checked tracking only: the line geometry was wrong (collapsed plane cache) until the 2026-12-08 fix, which gives a median 0.21 mm from Revo's cloud on a replayed handheld scan ([report](reports/2026-12-08-laser-planes-usb.md)); live check open |
  | Single Line + Marker / Global Marker | offered; app runs on a rotating turntable 97-98 % tracked |
  | Cross Lines + Color | offered; captures, Stop / Continue and saves at ~14 fps; tracking of a moving object not tested (the turntable test tracks the static desk) |
  | VCSEL Rapid | runs (stereo geometry in every frame) but ~1.9 fps, device-limited; not offered |

- **In the app (2026-12-17):** Find Scanners lists the POP 4 on USB, every mode except VCSEL Rapid
  is offered. A `2207:110C` camera is opened only after the POP 4 identity check (the MetroX shares
  the ID; [report](reports/2026-12-16-pop4-identity-guard.md), not yet run with a real POP 4).
  Full-field HD + Marker over USB was scanned hand-held on 2026-12-11
  ([report](reports/2026-12-11-ff-marker-quality.md)).
- **Wi-Fi unchanged (2026-12-07, cable unplugged):** every Wi-Fi mode streams with geometry on
  this branch, frame rates as on 2026-11-10, all 14 Full-field health checks after VCSEL /
  Hybrid / laser runs passed. Cross Lines has line geometry in only ~20 % of frames on the
  turntable scene, the same with `origin/dev`'s build (open).
  [scan-modes.md](architecture/scan-modes.md) "Wi-Fi regression check".
- **Replays** of the USB app runs give the live poses exactly for marker and Feature tracking,
  after a fix: a continued pass lost the laser planes its first session started with
  (`capture.rs`; not USB-specific). Colour-tracked passes replay exactly since the colour pairing is
  logged (2026-12-07, [color-replay](reports/2026-12-07-color-replay.md)). HID note §8.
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
- Raw recordings are compressed (merged; the branch was `agent/j-20261210-153546-9e81`): chunked
  file, zstd level 1 only where smaller, 2-4 worker threads, old plain files still read. Measured
  on synthetic laser frames only (ratio 2.5-5, 2 threads >= 580 MB/s in); **open:** a real 100 fps
  laser scan to see the real ratio and that no record is dropped (the MSVC build with `zstd-sys` is
  done, [release-licences](reports/2026-12-16-release-licences.md)).
  [scan-sessions.md](architecture/scan-sessions.md) §8 "Compressed raw recordings".

### 1.3a Turntable, Global Marker, thin walls (2026-12-09..16)

- **Motion: Handheld / Turntable / Auto**; markers on the turntable and on the table are split into
  two rigid sets; the laser crop never cuts part surface; Feature and Color follow the object.
  Simulator and replays, one six-pass real scan; live check open.
  [scan-modes.md](architecture/scan-modes.md) §4a.
- **Global Marker workflow** (Capture Marker Map, Import Revo Markers, track against a map): simulator
  and one offline replay, no live test. [report](reports/2026-12-09-global-marker-workflow.md).
- **Thin-wall alignment** places the two faces of a wall that share no surface; weak ones stay a
  guess. [report](reports/2026-12-15-thin-wall-align.md). Its thickness has a range: where the scans leave
  it open the placement is a guess, and a measured thickness can be given on the Align card.
  [report](reports/2026-12-24-wall-thickness.md).
- **Tracking gates** (support floor, 60 mm / 25° in 200 ms jump limit, re-lock confirmed by a second
  frame) after the hand-held Hybrid HD tests of 2026-12-15 (Color lost tracking, Feature judged not
  good); not retested live.
  [report](reports/2026-12-15-hybrid-color.md).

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
  The live mask tracks on the whole scene and fuses only the object (the turntable filter sees the
  whole frame; a "Scene" choice, automatic by default); simulator truth masks measure it without a GPU
  ([reports/2026-12-07-ai-mask-tracking.md](reports/2026-12-07-ai-mask-tracking.md)).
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

1. **Scans with a moving scanner**: the main gap. Tried: Full-field HD + Marker (USB hand-held on
   v5.3.99, 2026-12-11), Full-field HD + Feature (Wi-Fi, old v5.3.94 only), Cross Lines + Marker
   (2026-12-12), Hybrid HD + Color and + Feature (hand-held over USB 2026-12-15, before the
   tracking gates: Color lost tracking, Feature not good; not retested). Not tried: VCSEL Rapid,
   Single Line, Cross Lines + Color, Full-field + Color, Full-field + Feature on v5.3.99, Global
   Marker with a real map. Order in [HANDOFF.md](HANDOFF.md) §5.
2. **USB robustness:** plug / unplug while the app runs (the 30 s give-up path is untested live);
   the extension-unit wedge after laser starts has not recurred since the commands moved to HID
   (2026-12-07), but ~30 clean starts are not proof; USB restart works since 2026-12-06
   (`sync; reboot` over the USB shell, app: Restart Scanner), not yet tried as recovery of a hung
   media server.
3. **USB modes still to check:** Color and Feature tracking (Cross Lines + Color, Full-field,
   Hybrid) with a moving scanner; a faster VCSEL format; Hybrid after a VCSEL run (the projector
   type, HID note §6); a flat-target accuracy check; the transport shown in the device list in a
   window.
4. **Laser lines:** the factory model pairs the lines without calibration (default since
   2026-12-09, replays only; a live pass must show points from the first frame and no
   "Calibrating" message); marker passes calibrate the full cross fan when the model is missing
   ([report](reports/2026-12-08-laser-planes-usb.md)); Cross Lines + Color's dot pose is in the
   red-rectified frame and the lines in the blue one, which must be converted for a moving scan
   (capture note §6).
5. **Single Line + Marker map drift** with only 5-6 markers (up to 2.6 mm on `default120`).
6. **IMU** is off on firmware v5.3.99; tracking has no motion prior.
7. **Presets** Face, Shiny, Outdoor untested.
8. **Live AI mask** on a real POP 4 hardware scan with colour enabled (real SAM 2.1 GPU run,
   `live_mask.bin` replay, and `--auto` simulator run done 2026-12-06; POP 4 + host-depth modes open;
   the scene/object tracking choice is measured on simulator truth masks only, 2026-12-07).

9. **Live checks of 0.4.0 features built offline:** the Global Marker workflow, turntable
   scanning with markers on turntable and table, the POP 4 USB identity check, Apply + restart in
   Scanner Wi-Fi, Windows 10 (only Windows 11 was used). [releases/v0.4.0.md](releases/v0.4.0.md)
   marks them `[check]`.

### B. Code work that needs no scanner

1. **Replay of every mode:** done in the app: `scancraft --replay-pass` replays laser, Hybrid and
   the other modes (a Cross Lines pass replayed 1,123 of 1,123 states,
   [codex-feedback](reports/2026-12-12-codex-feedback.md) §1); only the `pipeline_replay` example is
   Full-field only. Color-tracked passes replay with their logged colour pairing (2026-12-07).
2. **USB code items:** an automated test of the USB stream lifecycle; the laser-mode tracker shows
   "Tracking" when no fixed pose comes; the remaining low review findings
   ([phase 3 review](reports/2026-12-03-usb-phase3-review.md)).
3. **Make Solid:** thin rim handles (genus 14 on the real shell, 10 before the automatic isolation
   changed on 2026-12-23, see C 5; 4 with Close tunnels, measured on the 10); bracket screw holes closed
   by the Poisson solve. [open-issues.md](open-issues.md) §2.9 item 2.
4. **Reconstruct:** laser-lattice suppression depends on the support radius; a few marker sites
   remain (M36, M43, S2-M44, S2-M12). §2.4.
5. **Alignment:** turned-over plates (no offered alternative is right), a wrong member scoring
   Fair can pull a neighbour, the fixed 1.2 mm re-fit limit. §2.8 item 2, §2.9 item 1.
6. **Isolation:** flat parts on a table and parts on a turntable are found since 2026-12-23
   ([isolate-flat](reports/2026-12-23-isolate-flat.md)). Left: clutter within 1.5 mm of the part or
   larger than it, a plate whose side was not seen; for Plane Cut, floating clutter within the join
   gap. §2.5, §2.9 item 4.
7. **Capture records:** parameters per processing step, replay of a pass in the window (`live_mask.bin`
   recording and deterministic replay done 2026-12-06). §4.2, §3.4.
8. **UI residues** (§3.5): all items closed and Windows-verified on `agent/ui-residues`
   ([ui-round-4](reports/2026-12-03-ui-round-4.md),
   [ui-residues-flaky](reports/2026-12-06-ui-residues-flaky.md)).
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
5. **Genus 14 instead of 10 on the real shell** (Make Solid, automatic isolation): the new isolation
   keeps stickers of S2 that were cut out before, and the solid gets four more small handles on
   the thin rim. The surface is not worse and the wall is the same; a lower genus would cost real surface.
   Accept it, or have the rim handles worked on first.
   [isolate-flat](reports/2026-12-23-isolate-flat.md) §8.

### D. Planned, not started

1. **Mesh edit tools / brush-painted areas before Make Solid** (waits for the user's go). §4.7.
2. **Auto Turntable** (Bluetooth) light source.
3. **A second scanner driver** using the bring-up guide.
