# Handover (2026-11-17, updated 2026-12-17)

For whoever continues this work, in particular on a machine other than the one it was developed
on. Read this, then [architecture/scan-modes.md](architecture/scan-modes.md) (what works) and
[protocol/device-internals.md](protocol/device-internals.md) (how the scanner really behaves).
`AGENTS.md` in the repository root holds the working rules and the dated session log.

The public repository starts from one squashed commit; the commit-by-commit history up to
2026-11-17 exists only on the original development PC.

## 1. Where things stand

**2026-12-17 (release 0.4.0, branch `agent/release-prep`, built on `agent/integ-1216`):** the draft
notes are `releases/v0.4.0.md`, the steps to publish `releases/CHECKLIST.md`. What was added since
the 2026-12-11 block below (each bullet names its report in `reports/`):

- **USB on Windows is in the app**: Find Scanners lists the POP 4 on USB, every mode except VCSEL
  Rapid is offered, shell commands go over HID (2026-12-07), the scanner's own network settings can
  be changed from the Connect stage (2026-12-06, `protocol/wifi-modes.md` §3). Since 2026-12-16
  a `2207:110C` camera is opened only after the POP 4 identity check (Y16 frame sizes, then the
  firmware major version), because the Revopoint MetroX shares that USB ID
  (`2026-12-16-pop4-identity-guard.md`; unit-tested, **not yet run on Windows with a real POP 4**).
- **QuickLZ decoder replaced** (2026-12-12, MIT/Apache-derived; the old releases were deleted,
  open-issues 4.13). Release builds carry the licence files and generated notices, and refuse a
  GPL / LGPL / AGPL dependency (`2026-12-16-release-licences.md`).
- **Turntable scanning with markers on the turntable and on the table**, Motion Handheld /
  Turntable / Auto (`2026-12-12-turntable-markers.md`, `2026-12-14-turntable-crop-keep-part.md`,
  `-feature-color.md`, `-fix2.md`), and the fixes after the six-pass scan of 2026-12-12
  (`2026-12-12-codex-feedback.md`): marker laser crops follow the part, Auto switches to
  Turntable on repeated two-group evidence.
- **Laser lines**: the scanner's factory model `metroExtra.bin` is decoded and pairs the lines by
  default, with no calibration (2026-12-09/10, `2026-12-10-metroextra-decode.md`; replays only).
  Laser frames are processed on several cores (`2026-12-10-parallel-frames.md`,
  `2026-12-10-serial-step.md`) and raw recordings are compressed while scanning
  (`2026-12-10-compressed-recordings.md`).
- **Full-field HD + Marker accuracy** over USB (`2026-12-11-ff-marker-quality.md`) and the
  **Global Marker workflow** (Capture Marker Map, Import Revo Markers, track against a map,
  `2026-12-09-global-marker-workflow.md`; simulator and one offline replay, no live test).
- **Hybrid HD**: working window 200-600 mm, white LED fill for Color, and tracking gates after the
  owner's hand-held tests of 2026-12-15 (Color lost tracking, Feature was judged not good) (support
  floor, 60 mm / 25° in 200 ms jump limit, re-lock confirmed by a second frame)
  (`2026-12-15-hybrid-color.md`; no live retest).
- **Alignment of the two faces of a thin wall** (`2026-12-15-thin-wall-align.md`).
- **Capture fixes of 2026-12-16**: a preview stop could close the new capture's stream
  (`2026-12-16-preview-capture-race.md`), a test race in the capture-stop CSV
  (`2026-12-16-capture-stop-flake.md`). Marker line-piece rules exist but are **off by default**
  (they dropped real stickers crossed by a laser line, `2026-12-16-marker-line-pieces.md`,
  open-issues 3.6); grey marker candidates are hidden in the Camera View, Display options shows
  them again (`2026-12-16-marker-candidates-ui.md`).
- **Builds without Windows**: Linux and Windows (MSVC) cross builds in the pool and
  `packaging/cross/dev_release.sh` for dev builds (`packaging/cross/README.md`,
  `2026-12-03-msvc-cross-build.md`, `2026-12-04-cross-build-wine.md`).
- Open before the tag: the live checks listed in `releases/v0.4.0.md` (marked **[check]**).

**2026-12-11 (branch `agent/buttons`):** the scanner's buttons act while a stream runs: **Play**
starts a capture from the live preview (as Start Capture, or says why not) and stops a running
one, **+ / −** step the setting that captures the points (laser exposure in the laser modes,
exposure in the others; as the Camera View's slider, over USB at the next start), **M** picks the
next setting + / − change (marked in the Camera View, whose settings are now always shown).
Details: `docs/protocol/frame-header.md` §4.

**2026-12-06:** the one-page summary of what is done and what is open is now
[STATUS.md](STATUS.md); the dated updates below are the history behind it. Merged since the
2026-12-04 block: USB colour and Hybrid HD, the USB review fixes, laser modes over USB (Cross
Lines + Marker, Single Line + Marker with a pose guard), the exact Kabsch solver everywhere.

**Update 2026-12-04 (current):** merged on `dev` on 2026-12-03 since the note below, or confirmed
after it (the evening integration `agent/integ-1203c` and the USB session):

- **align-rim-slide** (a pass that slid along a trimmed rim is re-fitted and flagged weakly held,
  never Good), **ui-round-4**, **live-ai-mask** (fusion waits until the object is locked; a lost
  mask still moves the tracker without fusing; a mask left on can be turned off; the mask is not
  recorded) and the solid-surgery verification fixes. Reports:
  `reports/2026-12-03-{align-rim-slide,ui-round-4,live-ai-mask,solid-surgery}.md`.
- **USB phase 3** (`039589a`..`4fa5cfa`) and its post-merge review
  ([report](reports/2026-12-03-usb-phase3-review.md): 3 medium, 9 low, for the USB session; the
  two low ones about the docs are done; note
  [handover/2026-12-03-for-the-usb-session.md](handover/2026-12-03-for-the-usb-session.md)).
- **Two user decisions (2026-12-03):** Make Solid's **Close tunnels is off by default** (it closes
  real holes scanned from one side on 5 of 12 plate variants and nothing separates them from
  invented tunnels), and **automatic steps leave the user the choice**.
- Planned, not started, waits for the user: mesh edit tools (open-issues §4.7).
- Ranked open problems: [open-issues.md](open-issues.md) "State on 2026-12-04". Dev builds of
  `dev` can be made as a pool script step: `packaging/cross/README.md`.

**Update 2026-12-03 (superseded by the block above, still accurate for its items):** everything described below is merged on `dev` (branch
`agent/integ-1203`); each report gives its own test run, and the head was not re-run as one.
What is new since the 2026-12-02 note:

- **POP 4 over USB, phases 0-2** (`cb7d7af`): the driver is split behind control/media
  transports with Wi-Fi behaviour unchanged, and the platform-independent USB link lives in
  `crates/scancraft-driver-revopoint/src/usb/`. Over Windows' own drivers the control API, the
  calibration file channel and Full-field HD depth (12.4-12.7 fps, 0.19 mm cylinder RMS on a can)
  work. **Phase 3 (2026-12-03, branch `agent/usb-phase3`):** the Media Foundation / KS binding
  (`src/usb/windows.rs`) and USB discovery. Results:
  - Full-field HD with Feature or Marker tracking runs through `RevopointDriver::connect`, 12.6 fps,
    0 lost;
  - preview and scan work on one connection;
  - the first frame comes after ~6 s;
  - a USB recording replays offline.
  Colour and the other light sources are refused over USB with a message. A scripted app run over USB
  worked (find, connect, preview, scan, save, exact replay). Evidence: [protocol/captures/2026-12-03-usb-phase3.md](protocol/captures/2026-12-03-usb-phase3.md).
  Plan and test rules: [architecture/usb-transport.md](architecture/usb-transport.md).
- **Windows installer and icons:** the Inno Setup installer (`packaging/windows/`) and the
  laser-scanned-cube icon suite (`packaging/icons/`: app, setup, shortcut, `.scancraft` /
  `.scancraftz` file-type icons, Linux desktop/hicolor assets). Setup can now close a running
  ScanCraft (the app answers `WM_QUERYENDSESSION`; a running capture is stopped normally first).
- **Clean / Mesh:** Plane Cut's safety net (a "table" that would delete the body starts at the
  grid), hole-by-hole picking in Fill Holes, and Make Solid's **Close tunnels** option (handle
  surgery, off by default because it can also close real holes scanned from one side: genus
  10 → 4 on the real shell in 5-7 s).
- **AI:** the AI-model installer task and AI Object on Clean and Scan (named AI Segment / live AI mask
  until 2026-12-27; [report](reports/2026-12-02-ai-entry.md)); the MCP tool catalogue is a design with measured
  use cases ([architecture/ai-agent-tools.md](architecture/ai-agent-tools.md)).
- **Scanner guide:** a manual and conformance kit for bringing up another scanner
  ([guides/adding-a-scanner.md](guides/adding-a-scanner.md)); no third-party driver has been
  written with it yet.

End to end, a **static scene** works in every POP 4 mode over Wi-Fi (Full-field HD, VCSEL Rapid,
Hybrid HD, Cross/Single Line) with Feature / Marker / Color tracking where the mode has it;
projects save and open as `.scancraft` / `.scancraftz`; every real-scanner pass records its raw
streams and replays headless. Moving-scanner tests are still the main gap (§5), and the
open problems are ranked in [open-issues.md](open-issues.md) "State on 2026-12-04". The highest
full workspace count in the 2026-12-03 reports is 925 passed, 0 failed, 22 ignored
([scanner-guide report](reports/2026-12-03-scanner-guide.md)); the merged head was not re-run
for this documentation update.

**Update 2026-12-02 (superseded — the branches named there are merged):** open branches, running
pool chains and the decisions waiting for the user were listed in
[reports/2026-12-02-status.md](reports/2026-12-02-status.md). The integration branch
`agent/j-20261202-131026-22b6` and `agent/usb-plan` are now merged.

**Update 2026-11-30 (server-side agent-pool chains, checked on the real Revo scans):** Reconstruct
keeps fine relief (emboss / engraving 42 / 21 % → 97 / 85 % on the synthetic scenes; on the real
shell the laser lattice stays suppressed and boss B's recess is right;
[report](reports/2026-11-29-relief.md)) and Align All shows per pass when another placement fits
almost as well ([report](reports/2026-11-29-align-all.md)). Later the same day: the new automatic
isolation is merged after its fix chain (no false "not sure" on the real scans;
[report](reports/2026-11-30-fix-clean-iso.md)); an accepted ambiguous placement stays marked as a
guess; the real Revo scans are a published test set (`testdata/README.md`). Make Solid's tilt correction between passes is merged too
(2026-12-01): on the real scans it gives the same solid as before (its offset-only fallback acts,
the tilt is refused there). Evaluations: `tools/eval/run.sh` / `compare.py` (`tools/eval/README.md`). **0.3.0 (2026-12-01)** for the first test
session with a moving POP 4: capture records complete after Stop (a save waits for the scan
worker), a device error ends the capture, Plane Cut / Isolate on the selected pass when passes are
unaligned, Export to the project folder with a mesh format once a mesh exists, Make Solid anchored
on the reference pass with its corrections in the Mesh card. UI cleanup list: open-issues §3.5.
Open points: open-issues §2.8.

**Update 2026-11-29, later (follow-ups, branch `agent/day-integration`):** the app now uses the new
marker rule, shows Remove Strays' marks through the surface, lays out the Plane Cut toast cleanly
and shows an ambiguous alignment with its alternative placements
([report](reports/2026-11-29-app-followups.md)); Reconstruct's new edge pinholes are mostly gone
([report](reports/2026-11-29-mesh-edge-holes.md)); the laser-stray test keeps edge points by the
plane of their own layer, checked on the real Revo scans. Remaining items: open-issues §2.7.

**Update 2026-11-29 (agent-pool overnight jobs, merged into `main`): Clean step, holes, marker
sites, alignment.** Four reports in [reports/](reports/): [Clean step](reports/2026-11-29-clean-step.md)
(an object chosen in Clean is final; every Clean tool shows what it deletes in red; Remove Strays
per pass; Remove Outliers uses Merge's 12 / 3 σ; Crop Box drawn with handles),
[holes and slots](reports/2026-11-29-mesh-holes.md) (both meshers keep small holes and slots open at
their width; Reconstruct now leaves small new holes along convex edges and rims, open-issues §2.7),
[marker sites](reports/2026-11-29-marker-sites.md) (halo sites on curved parts and Revo Fused
cut-outs filled; the app still has to call `marker_sites`), [alignment](reports/2026-11-29-align.md)
(symmetric parts: alternatives and an ambiguity flag the app does not show yet; Check Overlap
library). Nothing of it has been seen on screen or run on the real Revo scans. Follow-ups:
open-issues §2.7.

**Update 2026-11-28, evening (branch `agent/clean-plane`, not merged): Plane Cut in the Clean
stage, reviewed.** Remove Plane is replaced by **Plane Cut**: a plane that starts on the table found
in the shown passes (`scancraft_fusion::find_table`), shown with what it deletes in red, moved with
an arrow at the plane's corner, tilted with two rings marked X and Y, flipped or put on a clicked
flat spot, and deleting up to a 0.5 mm margin above it. Isolate Object then chooses among the
pieces that stood on that table (`segment_on_table`), and the cut is saved with the pass when the
plane is a table, so Merge, Align and Make Solid use the same choice. On the synthetic scenes all
16 checked passes keep the part with no table or clutter (the grille, `relief_fine`, the plates and
`flat_*` kept 0 % or everything before); on the real S3 scan it keeps 99.6 % of the import
isolation's object. The review fixes cover turntables (normal turned down, disc under the object),
parts split by a scan gap, non-table cuts saved as the table, the card going stale when passes are
shown or hidden, Flip wording and keys, the arrow over the part, Pick Surface and Choose Object.
**Not seen on screen yet** (no GUI while the scanner was in use): open Plane Cut on a real
turntable scan and check the arrow, rings, tint and counts. What the Clean step is for, its tools
and the ranked list of what to build next (first: stop the automatic isolation from cutting
passes the user already cleaned): [architecture/clean-step.md](architecture/clean-step.md);
numbers in [open-issues.md](open-issues.md) §2.5 problem 1 and §2.6.

**Update 2026-11-28, later (branch `agent/integration`, merged into `main`): review fixes of the capture records.**
No recording is written over or deleted without asking any more: a new recording never replaces
a file with data and a pass folder left by a crash keeps its id; Continue Pass waits for the
previous writer; staged recordings that a save could not move keep the tab open (it counts as
unsaved; the close question says what Discard deletes), and a continued session records into its
own `raw-<n>.bin` when it cannot append. Writers flush continuously, capture files are written at
the start and every 30 s, crash leftovers of never-saved projects are offered at the next start.
A pass with no points is kept when it recorded. Replay: per-session byte ranges, pipelines and
settings; laser planes recorded with the pass. Added passes name no foreign raw file. Serial hash
keyed per computer. POP 4 driver: a failed trigger-mode command ends the stream. Build script:
`git_dirty` right after unstaged edits. Scan-day checklist for the user:
`E:\Claude\build\scancraft-scanday\SCAN-CHECKLIST.md` (outside the repo). List:
[open-issues.md](open-issues.md) §4.2 "Review fixes".

**Update 2026-11-28 (branch `agent/integration`, merged into `main`): a scanned pass records everything needed to
use it again offline.** Per pass: the raw wire streams (`pass-<id>/raw.bin`, `raw_rgb.bin`,
recorded by default for real scanners through a non-blocking writer thread), `capture.json`
(app build + git commit, device model / firmware / capabilities, serial only as a hash, scan
settings, the setup commands sent, frame counts, recording statistics, exposure/gain changes,
turntable region), `tracking.csv` (pose, state and scores of every frame the live tracker
processed) and `calibration/` (the scanner's files, serial blanked). Project notes in the Save
card. A pass replays headless to the live poses (`--replay-pass`, see §4 "Replaying a pass").
The simulator now has a turntable scene (fixed scanner, turning turntable with markers, static
table and wall) and a rectified IR pair: Full-field turntable passes with Feature and Marker
tracking track a full turn to 0.5 deg / 2 mm, fuse without smear, remove the table, and align
with a handheld pass (Align All 0.4 mm / 0.06 deg from the truth). Fix found on the way: the
turntable plane fit (1 mm instead of 2 mm inliers) took a plane tilted ~2 deg through the
turntable disc and the table. Details and what is not recorded: [scan-sessions.md](architecture/scan-sessions.md)
§7, §8; [open-issues.md](open-issues.md) §4.2.

**Update 2026-11-27 (original PC, branch `agent/mesh-fixes`).**

- **The marker "depressions" are flat fills** (user). Every sticker leaves a hole in the scan.
  Our solids and Revo Scan's own result fill it with a flat spot, and on the curved dome a flat
  spot looks like a dent.
- **Fixed:** the fill continues the curvature round each site. The ring fit is a conic quadric
  (exact on spheres and cylinders). A curvature band is continued with its slope only where that
  is safe, and the fairing no longer sinks or folds rim sites. M1 and M4 no longer show a disc or a
  dent. Reconstruct's point-spacing estimate no longer jumps when a few points change.
- **The 0.1 mm rounded-rectangle line on the outside is real:** the boundary between two paint
  colours under a white stripe. Keep it.
- **Still open:** Reconstruct's laser-lattice suppression still depends on the support radius (one
  pit left at the upper hinge), the rim bulge at M36, faint domes at M43 and S2-M44 in Reconstruct,
  fills smoother than the scanned texture.

Numbers and the open list are in [open-issues.md](open-issues.md) §2.4.

**Update 2026-11-26 (branch `agent/project-file`, merged into `main` 2026-11-28): projects open with a
double-click.** A project is a folder with `<name>.scancraft` (older `project.json` folders still
open) or one `.scancraftz` bundle, which the app unpacks into a working folder while its tab is
open and writes back on Save. Open Project… takes either; the Save Project card saves as a folder
or a bundle (and moves the tab there); projects are locked while open; working folders left by a
crash are offered for recovery at start; `scancraft.exe <path>` opens a project and a second start
hands it to the running app (one app per user, so two apps never use the scanner). The installer
registers both file types. 2026-11-27: a project another PC has open asks Take Over / Open
Read-Only, a save over someone else's version asks Save Anyway / Save As…, Add Project takes
bundles, Open / Add Project Folder… are on the app bar buttons' right-click, unknown project-file
fields are kept. Details, decisions and what is left: [open-issues.md](open-issues.md)
4.1; layout: [architecture/scan-sessions.md](architecture/scan-sessions.md) section 8.

**Update 2026-11-26 (original PC, branch `agent/mesh-fixes`).**

- **No lettering.** The user confirmed that the Revo shell part's top is smooth. There is no
  moulded lettering or pad: every feature on its smooth surfaces is a marker sticker site or a
  cross-line laser artefact.
- **Fixed:**
  - Reconstruct now prepares the points: it drops strays and cuts and refills the listed
    stickers.
  - Make Solid drops laser strays per scan and equalises a scan's offset.
  - Marker sites are faired flush in both tools.
  - The bracket's screw hole stays open.
- **Still open:** some sites at rim edges, faint lattice dots in the solid, the new mesher
  filling screw-boss recesses, a sticker cut out of S2 by Isolate Object.

Numbers and the open list are in [open-issues.md](open-issues.md) §2.3.

**Update 2026-11-24 late (original PC): start with [open-issues.md](open-issues.md).** The branch
below is merged into `main`. A review found bugs in it, and the new mesher was compared with the
old one on the Revo shell scans. It is smoother on plain areas but destroys small raised detail.
The user also added requests: New Project in a new tab with a confirmation instead of silently
discarding the project, consistent placement of confirm buttons, and an Undo/Redo timeline. All
of that is written down there, with a suggested order. None of it is fixed yet.

**Update 2026-11-24 evening (branch `feature/clean-per-pass-meshing`, second PC).** On top of the
solid-model commit:
- **File dialogs:** Import Scan, Add Project and Open Project open native Windows dialogs
  (`apps/scancraft/src/file_picker.rs`, `rfd`); Save Project and Export have a Browse button.
- **Workflow order is now Connect → Scan → Clean → Align → Mesh → Export** (user decision).
  Clean works per pass: every tool runs on each *shown* pass separately (and on the merged model
  when shown); hidden passes are untouched. A pass's cleaned surface is `ScanPass::edit` (own
  frame, observation counts in `confidence`) and replaces the tracked / imported surface for
  alignment, merge and saving (`pass-<id>/cleaned.ply` + `cleaned_observations.bin`). The old
  project-wide "cleaned cloud" is gone (old projects open it as the merged model). Isolate Object
  needs exactly one shown pass. A cleaned captured pass cannot be continued or have frames
  discarded until Reset Cleaning.
- **Meshing rework** (`scancraft-mesh`): Reconstruct = `implicit.rs` (normals re-fitted from
  positions, robust implicit MLS, thin-wall side test, vertex projection) + `denoise.rs`
  (fold repair, bilateral normal filtering); Smooth = the edge-preserving smoother; new Fill Holes
  tool (`holes.rs`, Liepa: minimum-weight triangulation, refinement, fairing by sparse Cholesky).
  Measured on the user's two-pass shell scan with `examples/mesh_project.rs` (rebuilds a saved
  project's merge, meshes, prints roughness / holes, renders PNGs); numbers in merge-and-ai.md §7.
- **Done 2026-11-25:** `scancraft-mesh::solid` (`build_solid`) is in the Mesh stage as the
  "Make Solid" tool, next to Reconstruct (it takes the points, not the mesh). Since 2026-11-25 it
  takes the included, placed passes as separate scans (`solid_input` / `solid_points` in
  `app_project.rs`: object only unless "whole scene", scan id per pass), the merge weights as scan
  priority (equal weights: averaged), optionally the most trusted pass as a sharp scan, and the
  tracker's marker map of each pass as listed markers (normal from the pass's surface). Two-pass
  shell project: watertight, wall 3.2 mm, 279 holes filled, 6 markers removed. **Done 2026-11-26:** marker
  maps are part of each pass (`ScanPass::markers`, saved as `pass-<id>/markers.json`, kept
  through tabs, undo, Add Project / Add Passes and deletion), and Import Scan reads Revo's
  `marker_framework.mkf` next to the file (layout: `protocol/revo-marker-framework.md`); a
  listed normal replaces the surfel average in Make Solid. Review fixes: Continue Pass merges the
  new capture's tracker map into the pass's map (`PassMarker::merged`, same sticker within 3 mm)
  instead of replacing it; a non-finite marker is left out when saving and a damaged entry no
  longer makes the whole `markers.json` unreadable; the Make Solid panel counts, and the view
  draws, only the listed markers on the pass's surface (`markers_on_surface`, shared with
  `solid_points`).
- **Done 2026-11-25:** the orientation tools of merge-and-ai.md §8 — Auto Orient (an
  Accept/Reject proposal), Orient by Datums (plane / axis / point grown from a click onto world
  planes and axes), Scale from Lengths for imported passes, and Horn's start plus a
  nearly-collinear warning in Point Pairs (`scancraft-align` `horn`/`fit`/`datum`/`orient`/`scale`,
  app `app_orient.rs` / `ui_orient.rs`, ribbon group "Orient" on the Align stage). On the real
  shell scan Auto Orient finds no rim (correct for that merge, see `examples/orient_ply.rs`) and
  stands the part on its largest face (44.6°); a part with a clean open rim has not been tried.

**Update 2026-11-24 (version 0.2.0).** Merging several scans works: Align All (pose graph,
automatic table removal, wall-aware quality for inside/outside scans), Refine as a preview, Merge,
Isolate Object, Import Scan (PLY/OBJ/STL) and Add Project. Tested on three Revo Scan scans of a
thin shell part; details, the user's decisions on AI segmentation and the backlog:
[architecture/merge-and-ai.md](architecture/merge-and-ai.md). Windows installer:
`packaging/windows/build_release.ps1`. Next on the laptop: test merging with passes scanned in
ScanCraft, then the solid-model pipeline (watertight mesh, hole filling, marker removal; being
finished in `scancraft-mesh`) and the AI segmentation work in the order of merge-and-ai.md §4.

- The POP 4 driver (`crates/scancraft-driver-revopoint`) starts, streams and stops every scan
  mode the scanner has, on **firmware v5.3.99.20261010**. All light source / tracking
  combinations of the POP 4 produce geometry and track a **static** scene without losing frames.
- **Moving scanner:** tried with Full-field HD + Marker (USB hand-held on v5.3.99,
  2026-12-11), Full-field HD + Feature (hand-held over Wi-Fi on the older v5.3.94 only), Cross
  Lines + Marker (six-pass scan, 2026-12-12) and Hybrid HD + Feature and + Color (hand-held over
  USB, 2026-12-15, before the tracking gates: the Feature pass was judged not good and the stream
  stalled twice for about 3 s, the Color pass lost tracking; gates added, neither retested; Hybrid
  turntable passes were recorded too, `reports/2026-12-15-hybrid-color.md`). **Not scanned with
  a moving scanner:** VCSEL Rapid, Single Line, Cross Lines + Color, Full-field + Color,
  Full-field + Feature on v5.3.99 or over USB, Global Marker with a real map. This remains the
  most important open work.
- The scanner's IMU is off on firmware v5.3.99 (it reports status 0 to Revo Scan as well), so
  tracking runs without a motion prior. Earlier handheld results had the IMU.

## 2. First steps on a new machine

1. **Get the program.** Either the release zip (see the repository README) or build from source:
   `cargo build --release -p scancraft` and, for the device tools,
   `cargo build --release -p scancraft-driver-revopoint --examples`.
2. **Network.** Scanner and PC on the same network. The scanner's signal quality matters a lot:
   connected through a repeater it delivered a fifth of the frame rate. Discovery is a UDP
   broadcast (`{intent:0}` to port 8080); `cargo test -p scancraft-driver-revopoint --test
   test_discovery -- --nocapture` prints the scanner if it is found. The address used in all
   notes, `192.168.178.34`, is from the original network; substitute the new one.
3. **Check the firmware version** (`…/cgi-bin/zx_cmd.cgi?download=/data/firmware_version`, or the
   driver's connect log). Everything here was established on v5.3.99. If Revo Scan has updated
   the scanner since, re-check the three things a firmware change broke last time:
   command encoding (device-internals §1), the IMU, and the per-mode message sequences.
4. **Run the mode check** for each mode before debugging anything in the app:
   `mode_check <ip> <fullfield|vcsel|hybrid|cross|single> <feature|marker|global|color> <general|dark|…> [frames]`.
   It goes through exactly the code the app uses and prints frames, geometry and tracking.
   `MODE_CHECK_VERBOSE=1` adds one line per frame.
5. **Laser modes, first run on a machine:** the laser light planes are calibrated once per
   scanner and stored in the user's data directory (`%LOCALAPPDATA%\ScanCraft\laser_planes_*.json`),
   so a new machine has none. Run one Cross Lines and one Single Line scan with the **Normal**
   preset on a matte scene first (about 40 frames, a few seconds); the Dark preset refuses to
   calibrate. See §5 for the quality of that calibration. Since 2026-12-08 a Cross Lines +
   Marker pass calibrates itself from the markers ("Calibrating the laser lines · sweep slowly
   over the markers", a few hundred frames) and rejects a collapsed stored set
   ([report](reports/2026-12-08-laser-planes-usb.md)).

## 3. Rules for talking to the scanner

These are not style preferences; breaking them hangs the scanner's media server.

- **One client at a time.** Revo Scan, the app and the tools must not stream at once. The driver
  takes a lock file (`%TEMP%\scancraft-scanner.lock`) while streaming.
- **Never kill a streaming process** (no `timeout` wrappers, no Ctrl-C mid-stream, no closing the
  console). End through the app's Stop or let the tool finish; both stop capture, switch the
  emitters off and close the streams before dropping the connection.
- **If no frames arrive** (the driver reports "delivered no frame within 20 s" twice in a row):
  restart the scanner with `tools/scanner/scanner_reboot.sh <ip>` (`sync` + `reboot` through the
  control interface, back in about 35 s). The first stream after any boot often delivers nothing
  for several seconds; the driver waits and reconnects.
- **Restart over USB (2026-12-06).** `sync` + `reboot` through the USB shell restart the scanner
  (camera back after about 12 s, fully up after 35-40 s): the app's Restart Scanner button
  (Connect stage → Scanner Wi-Fi) or `examples/usb_wifi_mode.rs reboot`
  ([protocol/wifi-modes.md](protocol/wifi-modes.md) §3.1). Not yet tried as the cure for a hung
  media server over USB; if it does not help: Stop / Disconnect in the app first, wait about ten
  seconds (the stop sequence still runs in the background), then power-cycle the scanner.
- **USB: no control query during a stream (2026-12-06).** Over USB only the start sequence
  (trigger mode, the mode's setup after the first frame incl. the laser gain-map download, the
  colour setup) and the stop sequence (emitters off, close) may go to the scanner while a stream
  is open; nothing else, not even an exposure change. `0xb08` during a laser stream left the
  extension unit dead until a power cycle twice. The driver keeps exposure / gain changed during a
  USB scan for the next start (Full-field HD only), the laser auto exposure is off over USB, a new
  start sends the stop sequence before it drops a running stream, and a USB connect and the USB
  shell tools take the scanner lock (a second client is refused while one streams). Details: [protocol/captures/2026-12-04-usb-modes.md](protocol/captures/2026-12-04-usb-modes.md) §6a.
  Test switch (2026-12-11, not yet run live): `SCANCRAFT_USB_LIVE_EXPOSURE=1` lets only Revo's
  Full-field exposure writes (`0x488 0|1`, `0x911` within Revo's live 3000-5100 µs, `0xb07 0`)
  into a running plain Full-field stream (Feature / Color tracking) over HID, as Revo's own USB log
  shows them. Not the gain (`0x903`: Revo's USB log has none during a stream) and not Full-field +
  Marker / Global Marker (`0xb07 0` would switch off the fill LED that lights the markers): those
  wait for the next start. The app coalesces slider changes (at most about three writes a second
  per setting). First use per the live plan in
  [reports/2026-12-11-usb-missing-modes.md](reports/2026-12-11-usb-missing-modes.md).
- **USB: shell commands go over HID (2026-12-07).** Revo Scan sends every shell command to a POP 4
  as a `TRANS_CMD` report on the HID interface, never over extension-unit selector 7; the driver
  does the same, and the laser-start wedges stopped. Only those reports go to the HID interface
  (no probing). `SCANCRAFT_USB_COMMANDS=xu` brings selector 7 back for comparison only.
  [protocol/captures/2026-12-07-usb-hid-commands.md](protocol/captures/2026-12-07-usb-hid-commands.md).
- **Scanner Wi-Fi changes** (own network / join a network) take effect only after a restart, and
  the scanner keeps its Wi-Fi off while the USB data cable is connected. USB stays the way back
  whatever the Wi-Fi settings; never turn both modes off (the app refuses).
- **Lasers.** The driver switches the laser diodes off at stop (`0x483`, `0xb04 0`). After a
  crashed tool the blue lines can stay on: run any mode once and stop it cleanly, or restart the
  scanner.
- Start order for every mode, and why: device-internals §3. Do not reorder it.

## 4. Tools

Built with `cargo build --release -p scancraft-driver-revopoint --examples`; the main ones are
also in the release zip.

| Tool | Use |
| --- | --- |
| `mode_check` | one light / tracking / object combination end to end; the first thing to run |
| `stream_probe` | open any stream format in Revo's order, send timed DSP messages, per-plane brightness; for exploring |
| `exposure_probe` | step DSP messages on a running Full-field stream and watch IR / depth / colour |
| `live_scan` | minimal Full-field capture with plane-flatness check |
| `pipeline_replay` | replay a recorded **Full-field** stream (feature or marker tracking) through the app's pipeline, optionally in real time |
| `vcsel_eval`, `hybrid_eval` | depth quality and timing on recorded VCSEL / Hybrid streams |
| `laser_offline`, `laser_lines` | line extraction and planes on recorded laser streams |
| `tools/scanner/rd.sh "<cmd>"` | run a shell command on the scanner, print its output |
| `tools/scanner/dsplog_start.sh`, `dsplog_get.sh` | the DSP's own log: what each message meant and whether it was accepted |
| `tools/scanner/scanner_reboot.sh` | soft restart |

Recording: the app records every scan with a real scanner into the project (`pass-<id>/raw.bin`,
`raw_rgb.bin`; switch "Record raw streams of real scanners" in the Save Project card,
`%LOCALAPPDATA%\ScanCraft\settings.json` `record_raw`). A project not saved yet records into
`<working-folder root>\captures\<id>\` and its first save moves the files in. Recording needs
2 GB free on that drive to start and stops (scanning goes on) below 1 GB; a disk too slow for the
stream drops records from the recording, never frames from the scan (the status bar says so).
Measured 2026-11-28 with `cargo run --release -p scancraft-driver --example record_speed`:
322 MB/s on E: and 1.45 GB/s on C: (with `sync_data`), 0 records dropped at 8 MB/s; the POP 4
Full-field stream is 5.8 MB/s (plus ~1.5 MB/s RGB). For the tools, and for the app when its own
recording is off: set `SCANCRAFT_RECORD_DIR=<folder>` before starting; every stream is
written as `pop4_<time>.bin` (raw packets) and `pop4_<time>_rgb.bin`. Sizes: Full-field ~5 MB/s,
Hybrid ~7 MB/s, lasers 1–8 MB/s. Keep recordings out of the repository and delete what is not
needed. Other switches: `SCANCRAFT_EXPERIMENTAL_MODES=1` (start modes marked not implemented),
`SCANCRAFT_LASER_PLANES=<file>` (use / write this plane file), `SCANCRAFT_FMT_FIRST=1` (the old,
wrong format order; only to reproduce the Hybrid hang).

**Compressed recordings (2026-12-10).** New recordings (also the `SCANCRAFT_RECORD_DIR` ones) are a
chunked file with each record zstd-compressed when that is smaller, because a laser scan over USB
(104 fps, 2.6 MB YUY2 frames, about 280 MB/s raw) outran a laptop SSD. Everything in the repo that
reads a recording takes both forms (`scancraft_driver::recording::{open_span, open_file,
read_file}`, `container::RecordReader`; `decode_recording*` do it themselves); an external tool
that opens `raw.bin` as bytes must do the same or run with `SCANCRAFT_RECORD_COMPRESS=0`
(plain form). `capture.json`'s `recording` block gains `bytes_in`, `records_compressed`,
`compression_ratio`, `container`; `bytes_written` is still the file bytes. Format, numbers and
what is unverified (real sensor noise, MSVC build, a real disk at 100 fps):
`docs/architecture/scan-sessions.md` §8.

### Real-scan test data

The three Revo Scan scans of the shell part that the alignment, Clean and meshing notes measure
on (S1 outside, S2 and S3 inside) are the published test set `revo-shell-v1`: a GitHub release
asset, not a file in git. `tools/testdata/fetch.sh` downloads it (46.5 MB), checks the SHA-256
and prints the `SCANCRAFT_ALIGN_DATA=<dest>/revo-shell-v1/list.txt` line for the ignored
real-data tests (`crates/scancraft-align/tests/real_data.rs`, the app's
`make_solid_of_the_revo_scans_end_to_end`). It runs in Git Bash on Windows and in the Linux pool
sandboxes. Commands for the tests and the example tools, and how to publish a new set:
[testdata/README.md](../testdata/README.md).

### Replaying a pass

```text
scancraft --replay-pass <project folder | .scancraft | .scancraftz> <pass id> [--all-frames] [--out <folder>]
```

Headless (no window, no scanner). Decodes `pass-<id>/raw.bin` (+ `raw_rgb.bin`) with the pass's
`calibration/` files and the scan settings in `capture.json`, runs the frames through a fresh
pipeline and tracker, and prints frame counts and how the poses compare with the live run's
`tracking.csv` (max / median translation, rotation, frames whose state differs). Without
`--all-frames` it processes exactly the frames the live tracker processed (matched by device time
stamp): the same code reproduces the live poses (simulator and a POP 4 recording: < 0.0001 mm).
With `--all-frames` every recorded frame is processed (what a faster PC or a later algorithm
would see). `--out` writes `replay-pass-<id>.csv` (same columns as `tracking.csv`) and
`replay-pass-<id>.ply` (fused points). Library: `apps/scancraft/src/replay.rs::replay_pass`;
tests `a_scanned_pass_keeps_its_raw_stream_…`, `turntable_passes_…` (app) and the ignored
`a_pop4_recording_replays_as_a_pass_and_twice_the_same` (`SCANCRAFT_POP4_RECORDING`,
`SCANCRAFT_POP4_CAMPARAM`). Not reproduced: a Same Position pass's seed (it replays in its own
frame) and, for passes recorded before 2026-12-07, colour pairing that depended on arrival time
(live AI masks replay from `live_mask.bin`, the colour pairing from `tracking.csv`).
A continued pass replays session by session (each with its own byte range, pipeline and
settings; a session that recorded nothing is reported as missing frames). Laser passes use the
planes recorded with the pass (or calibrate online as the live run did), never the plane cache of
the PC replaying. A staging folder left by a crash (`<work root>\captures\<pid>-<ms>`, offered at
the next start) replays too: pass the folder.

## 5. Next: moving-scanner tests still open

Done so far (see §1): Full-field HD + Marker (USB, v5.3.99), Full-field HD + Feature (only on the
old v5.3.94), Cross Lines + Marker, Hybrid HD + Feature and + Color (first tests not good, gates
added). Still to run, most likely to work first. For each: markers in
view where the mode needs them, slow steady motion around a matte object at 25-35 cm, recording on.

1. **Hybrid HD + Color and + Feature** again with the 2026-12-15 gates and the 200-600 mm window.
2. **Full-field HD + Feature** on v5.3.99 and over USB, and **+ Color** (Marker is done).
3. **VCSEL Rapid + Feature** over Wi-Fi (~10 fps; not offered over USB). Expect tracking to
   need slower motion than Full-field; Revo Scan struggles at these rates too.
4. **Single Line + Marker** (pose from the markers alone: at least 4-5 visible in both cameras
   all the time) and **Cross Lines + Color** (needs a textured object).

What to look at when it goes wrong: the app's status pill (Tracking / Slow down / Tracking lost),
the frame rates in the status bar, and for marker modes the marker overlay (green = used; the grey
candidates are hidden unless Display options > Show marker candidates is on). Hybrid HD + Color
and Hybrid HD + Feature with Record colour (both links; Feature since 2026-12-30, tried over USB) and
Cross Lines + Color over Wi-Fi switch the white LED fill on (`0xb03 1`, `0xb02 0`,
`0xb12 255`; `color_stream.rs::WHITE_FILL`, `device.rs`); Full-field HD + Color, VCSEL + Color and
Cross Lines + Color over USB run with the fill off, so light a textured object yourself. A
recording plus the mode and what was done is enough to analyse afterwards: `scancraft
--replay-pass <project> <id>` replays every mode through the app pipeline (Color-tracked passes
recorded since 2026-12-07 replay with their logged colour pairing, `reports/2026-12-07-color-replay.md`).

**USB** runs every POP 4 mode the app offers over Wi-Fi except VCSEL (device-limited to ~1.9 fps
over USB): Full-field HD, Hybrid HD, Cross Lines + Marker / Global Marker / Color and Single Line
+ Marker / Global Marker, with the shell commands on HID since 2026-12-07. The laser modes ran
live in the app on a rotating turntable with Stop, Continue and a second pass (marker modes
97-99 % tracked, [HID note](protocol/captures/2026-12-07-usb-hid-commands.md) §7). That moved the
object, not the scanner: next is this section's list with a moving scanner over USB, then plug /
unplug while the app runs ([architecture/usb-transport.md](architecture/usb-transport.md)).

## 6. Known gaps and traps

- **Make Solid's solid still closes the bracket screw holes and keeps thin rim handles**
  (genus 10 on the real shell). The Poisson solve makes the holes, not the filler; the Close
  tunnels option reaches genus 4 in 5-7 s but is off by default, because it also closes real holes
  scanned from one side: [solid-holes](reports/2026-12-01-solid-holes.md),
  [rim-slits-2](reports/2026-12-02-rim-slits-2.md), [solid-surgery](reports/2026-12-03-solid-surgery.md).
  The open problems are ranked in [open-issues.md](open-issues.md) §2.9.
- **The installer and the AI-model download were not run here** (no Windows in the pool): the
  Inno Setup script, the file-type/icon wiring and the installer-triggered model download are
  compile-checked or tested headless only. The icon wiring was built and checked on Windows by
  the icon job;
  [ai-entry open points](reports/2026-12-02-ai-entry.md).
- **Replay:** `scancraft --replay-pass <project> <id>` replays every mode through the app pipeline
  (a Cross Lines pass replayed 1,123 of 1,123 states, `reports/2026-12-12-codex-feedback.md` §1);
  the `pipeline_replay` example is Full-field only. Color-tracked passes recorded since 2026-12-07
  replay with their logged colour pairing (`reports/2026-12-07-color-replay.md`); older ones use
  the pairing rule.
- **Laser lines pair through the scanner's factory model** (`metroExtra.bin`, decoded 2026-12-10;
  `PairingMode::Metro`, the default since 2026-12-09 when the scanner gives the model, so no
  calibration is needed; checked on replays, not yet live). Without the model, marker passes
  calibrate the full cross fan from marker-verified pairings (2026-12-08,
  `reports/2026-12-08-laser-planes-usb.md`) and the app shows "Calibrating the laser lines". The
  model agrees with the 48-plane set to 0.24° / 0.22 mm
  (`reports/2026-12-10-metroextra-decode.md`). `SCANCRAFT_LASER_PAIRING=planes|metro|metro+planes`
  chooses the pairing for tests.
- **Cross Lines + Color** keeps a second, dense model inside its pose estimator
  (`pipeline/src/dots.rs`); memory on long scans is untested.
- **Global Marker**: the two-step workflow (Capture Marker Map or Import Revo Markers…, then
  captures that track against the chosen map and share its frame) is built and tested on the
  simulator (2026-12-09, `docs/reports/2026-12-09-global-marker-workflow.md`) and on one offline
  replay of a USB Full-field + Marker pass (2026-12-11, `docs/reports/2026-12-11-usb-missing-modes.md`
  item 2); a POP 4 test is next. **Auto Turntable**
  (Bluetooth) is not built; ScanCraft's own turntable motion (Motion: Turntable / Auto) is.
- **Exposure and gain** work in Full-field HD since the register fix and the sliders are enabled
  again (`manual_exposure: true`); the app UI around them was last checked while they were hidden.
- **Presets other than Normal and Dark** (Face, Shiny, Outdoor) are untested.
- **USB** (Windows only): every mode except VCSEL is offered (see §5); plug / unplug while the app
  runs and a flat-target check are untested; Full-field + Color and Cross Lines + Color have not been
  scanned with a moving scanner (Hybrid HD + Feature and + Color have, 2026-12-15, before the
  tracking gates; not retested). Since 2026-12-16 a `2207:110C` camera is opened only after the POP 4 identity check
  (`reports/2026-12-16-pop4-identity-guard.md`; not yet run with a real POP 4). After
  a VCSEL run Full-field had no depth until `0x3001 6` selected its projector type again (sent by
  the Full-field and marker setups since 2026-12-07); Hybrid after VCSEL is not checked. Revo's
  stop sends a `stream_notify_param` we do not send (format unknown):
  [architecture/usb-transport.md](architecture/usb-transport.md),
  [protocol/captures/2026-12-07-usb-hid-commands.md](protocol/captures/2026-12-07-usb-hid-commands.md).
- `mode_check` computes the geometry twice per frame, so its ms/frame is about double the app's.
- Test data paths in the notes (`E:\Claude\…`) are from the original PC. Use any folder outside
  the repository; nothing in the code depends on that path. The Revo shell scans those notes
  name are the test set `revo-shell-v1` (§4, "Real-scan test data"); other recordings and
  evaluation output named there exist only on that PC.
- The Python client under `client/`, `scripts/`, `tests/` is an early reference client from the
  first protocol work. It predates all of the above and is not maintained.

## 7. Map of the documentation

[docs/README.md](README.md) lists every document with how far it can be trusted. Short version:
`architecture/scan-modes.md`, `protocol/device-internals.md` and the dated final sections of
`protocol/vcsel.md`, `hybrid.md` and `laser.md` are current; the older protocol notes contain
correct structure but several conclusions that were later overturned.
