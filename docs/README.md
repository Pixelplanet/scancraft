# Documentation map

Which document to read for what, and how far to trust it. The notes were written over several
weeks by different people and agents while the understanding changed; older ones keep their
value for structure and evidence, but some of their conclusions were overturned. Where two
documents disagree, the one higher in this list wins.

## Current (read these)

| Document | Content |
| --- | --- |
| [STATUS.md](STATUS.md) | **Start here for planning:** what is done and what is open (2026-12-17, release 0.4.0), area by area, open work grouped by what it needs (scanner, code only, user decision, not started) |
| [HANDOFF.md](HANDOFF.md) | Where the project stands, first steps on a new machine, rules for the scanner, next tests, known gaps |
| [handover/2026-12-03-for-the-usb-session.md](handover/2026-12-03-for-the-usb-session.md) | Dated note (2026-12-03) for the USB session: branches in flight, what meets USB, that day's rules; read it as of its date |
| [open-issues.md](open-issues.md) | Ranked open issues (a "State on 2026-12-17" list, the 2026-12-04 list kept after it), what is done and where, mesher / Clean / alignment measurements, user-requested features |
| [architecture/scan-modes.md](architecture/scan-modes.md) | Every scan mode and tracking mode, which combine, measured status of each, open items |
| [protocol/device-internals.md](protocol/device-internals.md) | Ground truth about the POP 4: control interface as a shell and its encoding rules, the DSP log, DSP reload on format change, the start order, the DSP's own name for every message, firmware v5.3.99 changes |
| [architecture/usb-transport.md](architecture/usb-transport.md) | POP 4 over USB: what Windows and published notes show, the plan (Media Foundation + UVC extension unit), phases and test rules. Phases 0-3 are built and merged (phase 3: Windows binding and USB discovery, Full-field HD, a scripted app run). Since 2026-12-07 shell commands go as HID reports like Revo's (`captures/2026-12-07-usb-hid-commands.md`), Cross Lines and Single Line are offered over USB, VCSEL stays off (~1.9 fps); since 2026-12-16 a `2207:110C` camera opens only after the POP 4 identity check. Hand-held over USB so far: Full-field HD + Marker (2026-12-11) and Hybrid HD (2026-12-15); plug/unplug and the other modes with a moving scanner are open |
| [architecture/scan-sessions.md](architecture/scan-sessions.md) | Projects, passes, alignment: the application's data model |
| [architecture/splatting.md](architecture/splatting.md) | Gaussian-splat output |
| [architecture/merge-and-ai.md](architecture/merge-and-ai.md) | Merging scans and AI object segmentation: decisions, Revo's approach, alignment test on real scans, plan |
| [../testdata/README.md](../testdata/README.md) | Shared test data (the three Revo scans of the shell part): what is in each set, how to fetch it (`tools/testdata/fetch.sh`), which tests and tools use it, how to publish a new set |
| [protocol/wifi-modes.md](protocol/wifi-modes.md) | How the POP 4 chooses its own access point or joining a network (`#OnOff=` flags read at boot), what Revo Scan writes, how ScanCraft can switch it safely (2026-12-06; no switch performed yet) |
| [protocol/frame-header.md](protocol/frame-header.md) | The POP 4's in-band frame header per stream format: where it sits, byte layout with evidence, the button field (byte 8 = key code, Revo's key map), what the driver logs and reports (2026-12-11; + versus − still open) |
| [protocol/revo-marker-framework.md](protocol/revo-marker-framework.md) | Revo Scan's per-project marker list `marker_framework.mkf`: byte layout with evidence, how it is used (import, alignment test) |
| [architecture/clean-step.md](architecture/clean-step.md) | The Clean step: what it is for, its tools, how Plane Cut finds the table and what it keeps, the ranked list of what to build next |
| [architecture/ai-agent-tools.md](architecture/ai-agent-tools.md) | The AI agent's MCP tool catalogue (63 tools, safety classes, server fronts) and the measured agent-loop use cases on the synthetic scenes and the Revo scans. Design; only what it marks "exists" is built |
| [architecture/ui-wording.md](architecture/ui-wording.md) | UI wording and button placement: the glossary, capitals and disabled-reason rules every text and button in the app follows |
| [guides/adding-a-scanner.md](guides/adding-a-scanner.md) | Manual for bringing up another scanner: vendor export (no driver), the driver contract, phases with exit criteria, the conformance kit, safety, legal and a starter prompt for an AI agent. The kit was validated with a broken fake per check; no third-party device has been brought up with it yet |
| [guides/scanner-bringup-checklist.md](guides/scanner-bringup-checklist.md) | The same bring-up as a tick-off checklist (one page per phase, exit criteria and safety sign-off) |
| [guides/scanner-session-tools.md](guides/scanner-session-tools.md) | POP 4 session tools (2026-12-11): `usb_shell_ro` (read-only key path / IMU query), `usb_scdiag` (post-mortem logger in `/data/scdiag`), `frame_header_keys` (offline button bytes of the frame header). Not yet run against a scanner |
| [reports/2026-12-03-usb-phase3-review.md](reports/2026-12-03-usb-phase3-review.md) | Post-merge review of USB phase 3: 3 medium, 9 low findings, for the USB session |
| 2026-12-03 reports: [solid-surgery](reports/2026-12-03-solid-surgery.md), [align-rim-slide](reports/2026-12-03-align-rim-slide.md), [align-two-face](reports/2026-12-03-align-two-face.md), [ui-round-3](reports/2026-12-03-ui-round-3.md), [ui-round-4](reports/2026-12-03-ui-round-4.md), [live-ai-mask](reports/2026-12-03-live-ai-mask.md), [eval-coverage](reports/2026-12-03-eval-coverage.md), [scanner-guide](reports/2026-12-03-scanner-guide.md), [msvc-cross-build](reports/2026-12-03-msvc-cross-build.md), [docs-refresh](reports/2026-12-03-docs-refresh.md) | What each job changed, measured and left open |
| 2026-12-04 reports: [docs-refresh](reports/2026-12-04-docs-refresh.md) | Status documents refreshed after the 2026-12-03 merges, with its review fixes |
| [reports/2026-12-09-global-marker-workflow.md](reports/2026-12-09-global-marker-workflow.md) | Global Marker two-step workflow: marker map capture, library, Revo import, passes in the map's frame (simulator) |
| [reports/2026-12-11-wifi-from-usb.md](reports/2026-12-11-wifi-from-usb.md) | What the USB work changed for Wi-Fi: packet drops counted, keys read from every packet (also paused), JPEG end-marker fix, 30 s Wi-Fi watchdog with hints, VCSEL USB rule limited to USB, auto preview after non-Full-field stops off over Wi-Fi (switch); live Wi-Fi checks for the next session |
| [reports/2026-12-11-usb-missing-modes.md](reports/2026-12-11-usb-missing-modes.md) | Every POP 4 combination that Wi-Fi or Revo has and USB lacks or runs worse, what was done offline (live Full-field exposure over HID and the other Revo-derived paths behind test switches, Full-field exposure analysis of the user's passes, Global Marker replay, VCSEL `PAIR` decoder, laser pause / resume design) and the ordered live plan for the next scanner session. Revo's USB sdk.log of 2026-12-08: `captures/2026-12-07-usb-hid-commands.md` §9 |
| [releases/v0.4.0.md](releases/v0.4.0.md), [releases/CHECKLIST.md](releases/CHECKLIST.md) | The draft public release notes of 0.4.0 (the tag build refuses a draft) and the steps to cut a public release |
| 2026-12-10 reports: [metroextra-decode](reports/2026-12-10-metroextra-decode.md), [compressed-recordings](reports/2026-12-10-compressed-recordings.md), [parallel-frames](reports/2026-12-10-parallel-frames.md), [serial-step](reports/2026-12-10-serial-step.md) | The factory laser model decoded, compressed raw recordings, laser frames on several cores, the serial step at 100 fps |
| [reports/2026-12-24-close-turn.md](reports/2026-12-24-close-turn.md) | After-stop loop closure (`scancraft_refine::close_pass`, `--replay-pass --after-pass`, `examples/close_pass`): 4-state simulator evaluation, 600-frame speed/memory, 14 rule ablations, hold-out + fresh hold-out, and review fixes |
| 2026-12-12..16 reports: [codex-feedback](reports/2026-12-12-codex-feedback.md), [turntable-markers](reports/2026-12-12-turntable-markers.md), [turntable-crop-keep-part](reports/2026-12-14-turntable-crop-keep-part.md), [turntable-feature-color](reports/2026-12-14-turntable-feature-color.md), [turntable-fix2](reports/2026-12-14-turntable-fix2.md), [hybrid-color](reports/2026-12-15-hybrid-color.md), [thin-wall-align](reports/2026-12-15-thin-wall-align.md), [pop4-identity-guard](reports/2026-12-16-pop4-identity-guard.md), [marker-line-pieces](reports/2026-12-16-marker-line-pieces.md), [marker-candidates-ui](reports/2026-12-16-marker-candidates-ui.md), [preview-capture-race](reports/2026-12-16-preview-capture-race.md), [capture-stop-flake](reports/2026-12-16-capture-stop-flake.md), [release-licences](reports/2026-12-16-release-licences.md) | Turntable scanning with markers, the six-pass scan's fixes, Hybrid HD window and tracking gates, thin-wall alignment, the USB identity guard (MetroX), the release's licence packaging |
| [research/](research/), [design/](design/), [tasks/](tasks/) | Early research notes (SAM 2.1, AI assistant, scan ruler), UI design proposals (Scan Setup) and the task briefs of 2026-12-06; read them as of their date |
| 2026-12-21/22 reports: [colour-geometry-s1](reports/2026-12-21-colour-geometry-s1.md), [live-speed](reports/2026-12-22-live-speed.md), [tracking-benchmark](reports/2026-12-22-tracking-benchmark.md); guide [tools/eval/TRACKING.md](../tools/eval/TRACKING.md) | Colour + geometry tracking stage 1, Hybrid HD at camera speed, every tracking mode scored against exact simulator truth |
| 2026-12-23/24 reports: [recover-after-loss](reports/2026-12-23-recover-after-loss.md) (trial, corrected), [recover-after-loss-3](reports/2026-12-24-recover-after-loss-3.md) (finished) | Finding the place again after missing or lost frames in Feature passes: targets against results, every case that got worse, counted work |
| 2026-12-23 reports: [track-again](reports/2026-12-23-track-again.md); audits [data](reports/2026-12-23-audit-data.md), [device](reports/2026-12-23-audit-device.md), [user](reports/2026-12-23-audit-user.md) with their fixes [app](reports/2026-12-23-audit-fix-app.md), [device](reports/2026-12-23-audit-fix-device.md) | A recorded pass tracked again and crash recordings recovered; what could lose or falsify work in saving, opening and undo, what the scanner is told when a start, stop or close goes wrong, and what the texts said wrongly |
| 2026-12-22/23 reports: [mesh-own-scan-noise](reports/2026-12-22-mesh-own-scan-noise.md), [mesh-own-recordings](reports/2026-12-23-mesh-own-recordings.md) | Merge, Reconstruct and Make Solid at the noise of our own scans, on synthetic scenes and on real recordings; what the review changed and what stays open |
| [reports/2026-12-24-wall-thickness.md](reports/2026-12-24-wall-thickness.md) | Alignment through a thin wall: the range of thicknesses the scans allow, an open one is a guess, and giving a measured thickness |
| 2026-12-25 reports: [save-dialog](reports/2026-12-25-save-dialog.md); [align-contested](reports/2026-12-25-align-contested.md), [align-equal-evidence](reports/2026-12-25-align-equal-evidence.md), [align-doubt-views](reports/2026-12-25-align-doubt-views.md); joint review fixes [closing](reports/2026-12-25-joint-fixes-close.md), [doubts](reports/2026-12-25-joint-fixes-doubts.md) | How a project gets its name and place; which placements Align All may call Good when pairs contradict each other; closing, saving and capturing without losing data; how long a doubt of a placed pass stays shown |
| [reports/2026-12-27-ai-object-easy.md](reports/2026-12-27-ai-object-easy.md) | AI Object made easier to reach and use on Clean and Scan: what changed for the user, what was only tested with stand-ins |
| [reports/2026-12-30-feature-pictures.md](reports/2026-12-30-feature-pictures.md) | Feature turntable scans in Hybrid HD with Record colour read the turn from their pictures: when, what stays the shape alone, replays |
| [reports/](reports/) | Dated task reports: what was measured, on which commit, and what stayed open. Current at their date; the status documents above are the merged summary |

## Per-mode notebooks (current at the end, history above)

These are lab notebooks: dated sections in the order things were found, including hypotheses
that were later rejected. Each starts with a status line; the **last dated sections are the
current state**.

| Document | Mode | Ends with |
| --- | --- | --- |
| [protocol/vcsel.md](protocol/vcsel.md) | VCSEL Rapid | §6: the 640x1024 slot pair (solved) |
| [protocol/hybrid.md](protocol/hybrid.md) | Hybrid HD | the format-order fix (solved) |
| [protocol/laser.md](protocol/laser.md) | Cross Lines, Single Line | 2026-11-10 sections: Revo's sequence, marker tracking, Dark preset, lines + dots stream |
| [protocol/markers.md](protocol/markers.md) | Marker / Global Marker tracking | written for Full-field; laser frames added in laser.md |
| [protocol/color.md](protocol/color.md) | Colour camera and Color tracking | 2026-11-01; frame pairing fixed later (scan-modes.md) |

## Reference (valid, with caveats)

| Document | Content | Caveat |
| --- | --- | --- |
| [protocol/modes.md](protocol/modes.md) | Revo Scan's full catalogue of modes, presets and parameters, with sources | §8 "implementation assessment" is from 2026-11-01 and superseded by scan-modes.md |
| [protocol/prior-art.md](protocol/prior-art.md) | What other projects published about Revopoint scanners | its inferences about exposure and Hybrid were made before the register fix |
| [protocol/captures/](protocol/captures/) | Notes from traffic captures and stream sweeps | 2026-11-01 firmware v5.3.94; the "no effect" results for exposure are explained in device-internals.md |
| [protocol/reconstruction.md](protocol/reconstruction.md) | Coordinate systems and calibration maths | written early; the driver's `calibration.rs` is authoritative |
| [protocol/next-live-tests.md](protocol/next-live-tests.md) | A test plan from 2026-11-02 | superseded; kept for history |

## Historical (do not act on these without checking)

Written during the first protocol analysis, partly from static analysis alone. They describe
transports and packet framing that the working driver does not use in that form, and contain
statements that later measurements contradicted (for example that `camera_id=21` always carries
depth, or the meaning of `0xb04`).

| Document | What it was |
| --- | --- |
| [protocol/overview.md](protocol/overview.md), [framing.md](protocol/framing.md), [commands.md](protocol/commands.md) | first protocol write-up |
| [protocol/developer_handoff.md](protocol/developer_handoff.md) | first implementation blueprint (carries its own correction note) |
| [protocol/lasers_and_markers.md](protocol/lasers_and_markers.md) | emitter control from static analysis; register meanings are now in device-internals.md §4 |
| [app_architecture_and_revo_analysis.md](app_architecture_and_revo_analysis.md) | early application design study |
| `../SCANCRAFT_PLAN.md`, `../reverse-engineering-plan.md` | the original plans |
