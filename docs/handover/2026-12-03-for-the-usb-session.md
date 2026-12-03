# Notes for the USB session (from the desktop session, 2026-12-03)

Read `docs/HANDOFF.md` and `docs/architecture/usb-transport.md` first; this note only adds what
happened elsewhere since phase 2 was merged (`cb7d7af`) and what touches your work.

## 1. Branches: what is in flight

- `dev` (= `main`, `560b221`) is the base for your work. Work in your own worktree and branch, as
  AGENTS.md says.
- **`agent/integ-1203c` is not in `dev` yet**; it waits for the user's OK after Windows tests and
  GUI checks. It changes the app widely (`apps/scancraft/src/app.rs`, `worker.rs`, `model.rs`,
  `project.rs`, `ui_panels.rs`, `ui_viewport.rs`, new `live_ai.rs`), plus `scancraft-slam`
  (track-only registration), `scancraft-pipeline`, `scancraft-align`, `scancraft-mesh` (solid
  surgery) and `scancraft-io/src/capture.rs`. It does **not** touch
  `crates/scancraft-driver-revopoint` or the Connect stage: those stay yours.
- To keep the later merge easy, keep app-side USB changes small and local (device list / transport
  label in `model.rs`, the connect path). If phase 3/4 needs changes in `worker.rs` or the scan
  pipeline, say so to the user so the two can be merged in a planned order.

## 2. Things that meet USB

- **Live AI mask (new on the Scan stage, in integ-1203c).** It needs colour frames and the
  scanner's own depth. The depth source follows the light mode, not the transport
  (`scancraft-pipeline`, `LightSource::FullFieldHd` -> `OnDeviceDepth`), so USB Full-field HD
  qualifies as long as its frames go through the same pipeline. Until USB colour works the mask
  holds every frame with "No colour": expected, not a USB bug.
- **Device info.** The connect pill, the Scanner card and the capture records (`capture.json`,
  serial stored only as a per-PC HMAC hash) read `DeviceInfo` (`firmware_version`,
  `serial_number`, `active_transport`). Over Wi-Fi the firmware comes from the UDP announcement;
  the USB connect has to fill these itself, or capture records of USB passes will be blank there.
- **Replay** (`scancraft --replay-pass`) reproduces live poses from `pass-<id>/raw.bin`; a USB
  recording should replay the same way. Worth one check once USB scans record.

## 3. Rules the user set today

- **Automatic steps must leave the user the choice.** Anything automatic gets a visible override
  and Undo, and is off by default where it can destroy real data. (Make Solid's "Close tunnels" is
  now off by default for this reason.) For USB: e.g. automatic transport choice when the scanner
  is on both cable and Wi-Fi should be visible and changeable.
- **Agent pool models:** Sonnet (or Haiku for mechanical work) by default, Opus only when a step
  really needs it, DeepSeek only on request.

## 4. Agent pool (if the laptop has `ap`; needs Tailscale)

Release `0239544` adds **script steps**: `ap start --run CMD --profile large --base BRANCH
--no-local` runs a command in a sandbox with no model (no token cost), e.g. the driver tests or a
dev build (use the whole command in `packaging/cross/README.md`, "Dev build as a pool script
step": a fresh sandbox lacks clang, lld, llvm, Xvfb and Wine, and without them there is no
installer and no release; draft release `build-<sha>`). Chains can resume (`ap chain resume ID`)
and waiting steps can be changed (`ap chain set`). Anything that needs the scanner stays on the
laptop; the pool has no USB.

## 5. Owned by the desktop session (don't duplicate)

- Merging `agent/integ-1203c` (and `agent/tunnels-off` on top) into `dev`.
- The installer's "could not close all applications" bug (`apps/scancraft/src/session_close.rs`:
  the Restart Manager sends `WM_ENDSESSION`, which the app ignores).
- The Recover dialog listing bundles with no changed files.
- Mesh edit tools (`open-issues.md` §4.7): planned, not started.
