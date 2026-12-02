# Scanner bring-up checklist

Fill this in while working through `adding-a-scanner.md`. One checkbox per exit criterion; add
the evidence (command output, capture file + frame, note path) under each phase. Keep it on your
driver branch — it is the progress report a reviewer reads.

**Scanner:** `<vendor / model / firmware>`
**Connection:** `<USB / Wi-Fi / Ethernet / vendor SDK>`
**Branch:** `agent/<scanner>-driver`
**Started / last updated:** `<date>` / `<date>`

---

## Phase 0 — Inventory

- [ ] Model, firmware, connection and discovery method written down
- [ ] Vendor software, its logs and its export formats listed (with log locations)
- [ ] Official SDK / existing open-source driver checked, licence noted
- [ ] Level 0 (vendor export) vs live driver decided, with a reason

Evidence:

```text
<notes, links, licence findings>
```

## Phase 1 — Observe

- [ ] Capture of discovery → connect → preview → start → stream → stop, for one mode
- [ ] Control vs media transport, ports/endpoints, plaintext vs TLS noted
- [ ] Start and stop sequences written down (byte-level, with capture frame numbers)
- [ ] Every claim tagged [C] confirmed or [I] inferred, with its evidence
- [ ] Sanitized note written under `docs/protocol/captures/` (no raw capture committed)

Evidence:

```text
<capture file (outside the repo), frame numbers, note path>
```

## Phase 2 — Talk (probe)

- [ ] Probe discovers/connects and reads identity + calibration
- [ ] Probe starts one stream with the correct setup order and stops it cleanly
- [ ] One frame decoded into a depth image / point cloud
- [ ] Flat-target plane RMS: `<value>` mm (sensor noise level: `<value>`)
- [ ] Known object dimension: `<measured>` mm vs `<true>` mm (`<error>` %)
- [ ] Two runs give the same result and leave the device usable

Evidence:

```text
<example command and its output>
```

## Phase 3 — Driver crate

- [ ] Crate `crates/scancraft-driver-<vendor>` created from the template, registered in the workspace
- [ ] `discover` + `connect` work for every supported transport
- [ ] `DeviceInfo` real and consistent; capabilities and mode table honest
- [ ] First mode: preview, start, steady frames, stop, disconnect
- [ ] `frame_index` and `timestamp_ms` monotonic; depth intrinsics correct; resolution matches info
- [ ] `pause_scan` / `resume_scan` stop and restart frames
- [ ] `set_parameter` sends what works, returns `InvalidParameter` for what does not
- [ ] Recording (`set_recording` + `recording_info`) writes the raw stream and describes it
- [ ] Driver tests green: `cargo test --release -p scancraft-driver-<vendor>`

Evidence:

```text
<test names, measured plane RMS / size from the driver code, recording file layout>
```

## Phase 4 — Conformance and replay

- [ ] `cargo test --release -p scancraft-driver-template` green (kit itself, unchanged)
- [ ] Kit passes on the real device (attach the report; note every skipped check and why):
      `cargo run --release -p scancraft-driver --example conformance -- --driver <vendor> ...`
- [ ] Every `Available` mode starts; every `NotImplemented` mode returns an error
- [ ] A recorded pass replays: `scancraft --replay-pass <project> <pass>`
      (decoder arm added to `apps/scancraft/src/replay.rs` first), poses match the live run
- [ ] Report pasted below

Evidence:

```text
<conformance report: 11 lines PASS/FAIL/SKIP>
```

## Phase 5 — App

- [ ] Driver registered in `apps/scancraft/src/app.rs`; app builds and starts
- [ ] Connect stage lists the device; connect works over each transport
- [ ] Static object: preview aims, scan starts, tracking is stable, stop keeps the pass
- [ ] Handheld scan: tracking follows, no smear, loss and re-lock behave
- [ ] Clean / Align / Mesh / Export on the scanned passes work
- [ ] A second person completes scan → mesh following only the app's UI

Evidence:

```text
<project name, pass counts, tracking numbers, screenshot paths (outside the repo)>
```

## Phase 6 — Contribute

- [ ] Driver tests and the conformance test are in the branch
- [ ] `docs/` note (or crate README): device, transports, modes that work / do not, measured numbers
- [ ] Capture notes sanitized; no raw captures committed
- [ ] No serial numbers, user names, Wi-Fi configuration or proprietary binaries in commits
- [ ] Workspace tests green: `cargo test --release --workspace`
- [ ] Branch pushed; result/report written

Evidence:

```text
<commit range, test counts (passed / failed / ignored)>
```

---

## Safety sign-off (required before any handheld or laser test)

- [ ] One client at a time; the vendor app is closed while ScanCraft runs
- [ ] Streams are always ended through Stop / the tool's own clean stop, never killed
- [ ] The conformance kit's own actions fit this device: `--gentle` on the first run, or only
      checks whose stop path is proven (`--skip-check stop_during_start,disconnect_after_errors`);
      `--skip-modes` until the emitters are known (guide §5)
- [ ] Vendor stop and emitter-off commands verified (lasers/projectors off after stop)
- [ ] Device recovery procedure written down (soft restart or power cycle) and tested once
- [ ] No firmware write, flash or factory reset performed
- [ ] No persistent device setting changed, or it is recorded with how to undo it
