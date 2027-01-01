# Scan sessions: projects, passes, modes and alignment

Status: adopted 2026-11-01 after review. This is the model the scan-mode work builds against.

## 1. Terms

| Term | Meaning |
|---|---|
| **Project** | One object (or scene) being digitised. Owns a single *project frame* (coordinate system) and all passes, alignments and outputs. Saved to disk as a folder. |
| **Pass** | One continuous capture session: a single scan mode, one tracker, one coordinate frame of its own. Can be paused and resumed (same mode, same tracker). |
| **Scan mode** | Light source × tracking mode × object preset (+ options such as colour), see `docs/protocol/modes.md`. **Fixed for the lifetime of a pass.** |
| **Keyframe** | A stored, posed frame of a pass: depth/points, optional IR, optional RGB image, optional marker observations. Can be discarded; the pass model is rebuilt from the kept keyframes. |
| **Alignment** | The rigid transform from a pass's frame into the project frame, with how it was obtained (reference, auto, manual, markers, same-position start). |
| **Output** | Something computed from aligned passes: merged point cloud, mesh, vertex colours, texture, Gaussian splat. Re-computable at any time. |

## 2. Rules

1. **One pass = one scan mode.** Changing light source, tracking mode, object preset or colour on/off ends the pass. Reasons: the device needs ~2 s to switch stream formats; modes differ in resolution, noise, calibration set (laser modes use the *blue* calibration, the others *red*), and tracking method (laser lines cannot track by geometry on the POP 4). Revo Scan also fixes the mode per scan.
2. **Exposure, gain, depth window** may change inside a pass (they don't change what the data is).
   **Pause / continue** keeps the pass (same mode, same tracker). **Continue Pass** after Stop is
   only for an object that has not moved (if it moved, start a new pass): the
   capture first *locates* the scanner on the pass's data (its markers in Marker modes, its
   surface in Feature / Color, confirmed by a second fit from an independent start) and fuses
   nothing until it has; it never carries on from the last pose. **Cross Lines + Color / Feature,
   handheld**, is placed by the colour pictures its captures kept (`pass-<id>/places.bin`, section 8):
   the laser lines are no model for the dots. A pass that has none is refused before the start.
3. **A new pass is always a fresh scan** (product owner, 2026-12-12; before, the Scan dock offered
   *Object moved* / *Same position*). It gets its own frame and is *unaligned* until the user
   places it on the Align stage (or, with Global Marker on a stored map, is in that map's frame).
   Nothing is located on the earlier passes and the question "was the object moved?" is gone.
   Only Continue Pass (rule 2) assumes the object has not moved. The old "Same position" start
   (seeded tracker, the `Locating` alignment state, the set-up's markers) was removed from the
   app; a project saved with `start: "same_position"` or alignment method `same_position` still
   opens (the start is kept as `PassStart::SamePosition` and written back on save, but nothing
   acts on it; the alignment method is shown as before), and the replay still understands
   recordings of seeded sessions.
4. **Alignment happens between passes, never inside one.** Inside a pass, tracking (+ keyframe discard) is responsible for consistency.
5. **Outputs never destroy inputs.** Merge, mesh, texture and splat are derived; passes, keyframes and alignments stay editable. A change of the inputs deletes the outputs made from them, says so, and Undo restores them (section 8).

### 2.1 Scan Setup, the pass strip and Continue (2026-12-10)

The settings of a capture are chosen in the **Scan Setup** dialog (ribbon Capture > Scan Setup, or
Scan Setup… / Change Setup… in the Scan card); the card only shows their summary.

- **Fixed per pass** (rule 1): scan mode, tracking, object preset, colour, motion and detail
  (point pitch). **Adjustable inside a pass** (rule 2): exposure, gain, depth window, laser settings
  (laser exposure / power), density.
- **Continue This Pass** (strip, browser, pass card) always runs on the *pass's own* fixed fields
  (`continued_config`), combined with the card's adjustable ones. It never mixes modes into a
  pass. If the card shows other settings, the strip says so and offers **New Pass, Other Settings…**.
  It is refused, with the reason, for an imported or cleaned pass, another scanner (serial; the
  model for a reopened project, whose serial is blanked), a capture or job running, no scanner,
  a pass mode the connected scanner cannot start now, or a pass without what its place is found on
  (`continue_refusal`, `locate_blocked`).
- A pass captured before this rule can hold sessions of different settings: the pass card shows
  **Mixed settings** (`mixed_segments` over the capture record) and its tooltip lists them.
- **New Pass, Same Settings** starts a pass from the last pass's setup (user decision Q3);
  **New Pass, Other Settings…** opens the dialog. Both take the depth window, exposure, gain and
  laser settings from the pass's last capture record, with what was changed while it ran.
- **The depth window follows the scan mode** while it is still the old mode's own (also when the user's
  exposure is kept); the notice says so. A window the user set stays where it fits. In Cross Lines and
  Single Line it changes nothing (the laser lines have a fixed range, 150-450 mm): the sliders are grey and
  show that range. Cross Lines + Color uses it for the dots.
- **First capture** of a session with no pass and no setup shown yet opens Scan Setup first (R15a),
  also for `Space`; later starts go straight to capture. Without a scanner Start says "Connect a
  scanner first".
- **Global Marker**: a start without a chosen map builds one while capturing; the dialog footer and
  the start message say so ("No map chosen: builds one while capturing"). A map capture adds no pass:
  the strip shows the map (markers, refine RMS) with **Scan the Object** / **Capture Again**.

## 3. Alignment workflow (Align stage)

- The first pass is the **reference** (identity in the project frame); the user can choose another.
- Per unaligned pass, the user picks a method:
  - **Auto**: global registration against the project model (FPFH-style features + RANSAC, then point-to-plane ICP), with an overlap/visibility score shown before accepting.
  - **Point pairs**: user clicks ≥3 corresponding points in a split view, then ICP refines.
  - **Markers**: if both passes observed the same marker dots *that are rigidly attached to the
    object*, solve directly from marker correspondences (exact, no geometry needed). Markers on
    blocks or the table around the object only help tracking within a pass (and same-position
    passes); once the object is flipped they no longer move with it, so the alignment must ignore
    them (marker sets are tagged per pass as "on object" / "environment", defaulting to environment).
- **Global refinement** after all passes are aligned: pairwise ICP between overlapping passes, then a pose-graph optimisation so the errors are spread instead of accumulated.
- **Merge** fuses kept keyframes of all aligned passes into one model (same surfel fusion as
  tracking, with a confidence filter, see section 6). Passes carry a weight by expected accuracy
  (laser lines > Full-field HD > VCSEL) so a precise pass wins where passes overlap; the user can
  exclude a pass or a region of it (lasso in the viewport) from the merge.

## 4. Colour, texture and Gaussian splatting

Colour is a **pass option** ("record colour"), not a scan mode; Gaussian splatting is a **project output**.

- A colour pass stores RGB keyframes (JPEG as received) with their camera pose (depth pose × RGB
  extrinsics `LC_RT.bin`, intrinsics `Prgb.bin`, distortion `Distort.bin`) and capture time.
  The RGB camera is a separate stream with its own timing, so an RGB frame's pose is interpolated
  between the depth poses around its timestamp; establishing a common clock between the RGB and
  depth streams is part of the colour work. RGB keyframes are selected for sharpness (motion blur
  ruins textures and splats).
- **Geometry** of the outputs comes from all aligned passes.
- **Appearance** (vertex colours, texture atlas, splat colours) comes only from RGB keyframes of aligned colour passes. Surfaces that no colour pass saw stay untextured / grey; the UI shows colour coverage so the user can add a colour pass where needed.
- So geometry-only passes (e.g. blue laser lines on a shiny part) and colour passes combine naturally once aligned. The constraint is coverage, not mode compatibility.
- **Gaussian splat** is trained from the RGB keyframes + poses of colour passes, initialised from the merged point cloud (which may include geometry-only passes). Areas without RGB coverage are excluded from the splat.
- Colour *tracking* (Revo "Color" tracking mode) is separate: it uses RGB features for pose and implies colour recording.

## 5. Software structure

```
driver (per vendor)  ─▶  SensorFrame { depth?, ir_left?, ir_right?, rgb?, imu?, timestamps, calib refs }
                              │
depth source (per light)      ├─ OnDevice (Full-field HD)        depth already in the frame
                              ├─ StereoMatch (VCSEL, Hybrid)     IR pair → depth
                              └─ LaserLine (Cross, Single)       IR pair → sparse 3D line points
                              ▼
tracking (per tracking mode)  Geometry (ICP+IMU) | Marker | GlobalMarker | Color(RGB-D)  → pose
                              ▼
pass                          keyframes (+rgb, +markers), tracker, model
project                       passes, alignments, outputs
```

- Each light source is a **depth source** module; each tracking mode a **tracker** behind one trait. A pass instantiates the pair its mode requires. New vendors add drivers; new modes add a depth source or tracker without touching the others.
- **Per-frame parallelism (2026-12-10):** the stateless, expensive parts of a frame (laser-line
  extraction in both images, marker detection, dense-depth back-projection) run on a small worker
  pool ahead of the sequential stage (`scancraft_pipeline::ParallelFrames`,
  `DepthSource::preparer` / `PoseEstimator::preparer`). Pairing, pose solving, tracking and fusion
  stay on one thread and see frames in arrival order, so results are identical to a sequential
  run. The live worker drops the oldest waiting frames when the window is full (newest-frame
  policy). Design, numbers and limits: `docs/reports/2026-12-10-parallel-frames.md`.
  The serial step itself is short (0.2 ms for Cross Lines + Marker, the whole worker loop 0.5 ms
  instead of 8-9 ms): the fingerprint of the IR pair and the Metro pairing run in the preparers, the
  feed hands each device frame to a worker as it arrives, previews are only made while the UI queue
  has room (`docs/reports/2026-12-10-serial-step.md`).
- Driver work per mode: device setup sequence, stream format, decoding into `SensorFrame`. Host work: the depth source / tracker.
- **Raw recordings** are kept per pass (`pass-<id>/raw.bin`, section 8) so a pass can be re-processed with improved algorithms; `SCANCRAFT_RECORD_DIR` still records elsewhere when the project's recording is off.

## 6. Noise (known issue)

Isolated noise points survive fusion because one observation creates a surfel. Planned:
- drop flying pixels at depth discontinuities already at back-projection (edge test as in the
  visibility check) — most of the noise comes from object silhouettes;
- surfel confidence from observation count and viewing-angle consistency, used as a *weight*
  rather than a hard cut: a surfel seen once is kept if its neighbours agree (surface support) and
  dropped if it is isolated, so legitimate edge-of-coverage surface survives;
- free-space carving: a surfel that later frames see *through* (as in the visibility check) is
  removed;
- a statistical outlier pass on merge.

Implemented (work package I): `DepthMap::to_point_cloud_with(BackProjection { edge: Some(EdgeFilter) })`
drops pixels with a depth step > 1.5 mm + 0.4 % of depth per pixel within 2 px, and pixels next to
holes (used by `OnDeviceDepth` and `Tracker::register_depth`). The fused model
(`scancraft_slam::SurfaceModel`) keeps per surfel `Σ|cos view angle|` and the normal agreement;
confidence = their product. A surfel is output if confidence >= 2.5 or the summed confidence of its
3 x 3 x 3 coarse cells (4 point spacings wide) is >= 24. Pose-led passes (laser lines) additionally
require the surfel's **own** observations to be spread out by at least 4 mm
(`SurfaceFilter::min_view_spread_mm`): the farthest scanner position from the first one plus 300 mm
times the largest viewing-direction change (`VIEW_ROTATION_MM_PER_RAD`). A wrong line pairing makes a
dense sheet from one viewpoint that the support rule alone would keep, while a real surface stays put
in the world as the scanner moves; the spread is per surfel, so real surface next to a sheet does
not vouch for it. Dense depth sources (Full-field HD, VCSEL, Hybrid) leave the rule off and keep
their output unchanged. Each keyframe stores a 1/4-resolution
conservative free-space view (`FreeSpaceView`, 40 KB) and carves both the fused and the registration
model; rebuilds replay the same carving. Outputs can now shrink: `Tracker::model_revision()` /
`take_update()` (Append | Replace) / `SurfaceModel::withdrawn_pending()` tell consumers when to
refresh. Settings: `TrackerConfig::noise` (`NoiseConfig::off()` restores the old behaviour).
Measured on the handheld recording `pop4_1793532555.bin` (first 175 frames): isolated points
(< 5 neighbours within 2 mm) 9675 -> 1152, lost frames 19 -> 5; over the full 455 frames tracking no
longer gets stuck in "lost" after frame ~170 (288 -> 5 lost frames).

## 7. Turntable capture

The available turntable is manual (rotates continuously, direction switch, no control link), so
there is nothing to drive; the mode is about processing. With a fixed scanner and a rotating
object, the static table and background dominate geometric tracking, which then reports "no
motion" and smears the object. Turntable capture therefore:
- fits the turntable / table plane in the first frames and removes it and everything outside a
  user-adjustable cylinder above it *before* tracking and fusion;
- tracks only the object (plus anything on the turntable, e.g. marker blocks placed on it);
- uses no IMU prior (the scanner does not move; the object does).
Revo's Bluetooth "Auto Turntable" (light source value 5) is out of scope until such hardware is
available.

Implemented as `scancraft_pipeline::TurntableFilter`, wrapped around any depth source by
`pipeline_for` when `ScanConfig::turntable_mode` is a turntable mode (default is now
`HandheldFreeform`). It pools the first 3 frames, fits the plane by RANSAC (normal with >= 0.3
along sensor +Z, i.e. the scanner looks down at less than ~70 degrees), raises it to a turntable disc
if one stands on the table (Marker and Global Marker on dense depth look for the disc's rim in up to
60 000 points; a disc may be the round foot of a part, so there it always stays in the cloud:
`TurntableRegion::base`,
[report](../reports/2026-12-22-turntable-plane.md)), picks the nearest sizeable above-plane cluster within 15 degrees of the
optical axis as the object, and keeps only points inside a cylinder (radius = 1.5 x object extent +
25 mm, height = object top + 25 mm; both overridable in `TurntableConfig`). The depth image is passed
on unfiltered (free-space evidence for visibility check and carving). `DepthSource::sensor_static()`
makes `PassPipeline` withhold the IMU from the tracker. Verified on synthetic data only so far;
a real turntable recording is needed (`replay_track` with `TURNTABLE=1`).

**Simulator check (2026-11-28).** The MockDevice has a turntable scene for `TurntableContinuous`
/ `TurntableStep` passes: the scanner fixed at 330 mm and 30 degrees elevation, the turntable
(105 mm disc, vase, canister, block, 16 marker stickers on the rim) turning under it, a static
table 8 mm below the disc top and a static wall behind; its IMU reports a scanner standing still.
Results (`crates/scancraft-pipeline/tests/mock_turntable.rs`, 2 degrees per frame, a full turn):
Feature tracking 179/179 frames tracked, pose error max 0.51 deg / 2.2 mm, vase surface median
0.06 mm / 95 % 0.21 mm from the true one; Marker tracking (markers on the turntable) 0.49 deg /
2.1 mm, 0.15 / 0.39 mm; no point of the static table fused, and none of the disc's top (since 2026-12-23 a
marker pass keeps the disc). Without the turntable
mode the static table and wall hold the pose still (0 of 30 degrees). Through the app (`app.rs`
test `turntable_passes_…`, 2.5 degrees per frame at 7 fps): both modes track, the capture record
stores the mode, the filter settings and the region, replays reproduce the live poses, and Align
All places both turntable passes onto a handheld pass of the scene within 0.4 mm / 0.06 deg.
Two things found: the plane RANSAC with 2 mm inliers chose a plane tilted ~2 degrees through
disc top and table (now 1 mm); and a depth window whose near limit cuts the turning object is an
edge fixed to the sensor that biases tracking to "no motion" (3.7 % too little turn with the POP 4
Full-field window 250-500 mm and the object at 230-260 mm): keep the whole object inside the
window.

Not known for a real turntable: the plane fit needs the table normal to have >= 0.3 along the
sensor's up axis (a view more than ~70 degrees down fails; `TurntableConfig::min_up`); the object
is the nearest sizeable cluster within 15 degrees of the optical axis (aim at it at the start);
markers belong on the turntable (they turn with the part), markers on the static table would track
the table instead; real depth noise, a turntable whose top is not flat, and hands in view while
turning a manual turntable are untested.

Single-shot capture (frames taken on click rather than continuously) is a capture option of any
pass, useful for step-wise turntable scans; the frames are tracked like any other.

## 8. Persistence

Project folder (form A): `<name>.scancraft`, the project file (JSON: passes, modes, alignments, settings, output metadata; relative paths only; opened by double-click) + per pass `pass-<n>/keyframes.bin` (packed points), `surface.ply` (imported), `cleaned.ply` + `cleaned_observations.bin`, `object.bin`, `rgb/` (colour keyframes), `raw.bin` / `raw_rgb.bin` (raw streams), `capture.json`, `tracking.csv`, `calibration/` (see below), `markers.json` (optional marker map: the tracker's, or Revo's `marker_framework.mkf` read with an imported scan) + `outputs/`. Opening a project restores everything editable. One project per folder. Older folders with `project.json` keep opening; saving one writes the `.scancraft` file and turns `project.json` into a stub that older versions refuse ("saved by a newer version") instead of opening a stale copy. A save is all or nothing (since 2026-12-23, below).

**`pass-<n>/places.bin`** (optional, since 2026-12-27; `scancraft_io::write_places`): what Continue Pass
finds its place on in a handheld Cross Lines pass tracked on the dot pattern. Frames of the dot tracker 10 mm or
5 degrees apart, from all captures of the pass: pose, thinned surface with normals, stored view, and the corners
of the colour picture (pixel, surface point, descriptor). In memory they belong to the pass's tracker
(`Tracker::set_place_frames`); a tracker made anew from moved or scaled frames has none.
The file begins with a key over the ids and poses of `keyframes.bin` (`scancraft_slam::poses_key`): when they are
others (a version that does not know the file has saved the pass since), the project opens without it and Continue
Pass is refused with the reason. When it cannot be read, it is an unread part like the others (below): named, kept by a
save, and Continue Pass asks to open the project again. Frames of a discarded stretch are in it too, marked by the
stretch itself: no place is found on them until it comes back. The Keyframes choice of a bundle covers it. It needs
colour pictures, so Record colour must be on (the setup says so); turntable passes of this kind cannot be continued.
The capture record's setting `dot_place` says per session that it ran with this rule; without it (older records)
a session replays as it ran.

**What a save, an undo and a delete may do to a scan** (2026-12-23,
`docs/reports/2026-12-23-audit-fix-app.md`):

- *All or nothing.* Every file of a save is first written beside its place (`.tmp`) and flushed; only when
  all are written are they renamed, the project file last, and files no longer needed deleted
  (`scancraft_io::fsutil::all_or_nothing`). A full disk leaves the project as it was. When a file cannot
  be replaced (another program holds it open), those already renamed are put back: each old file keeps a second
  name (`.old.tmp`) until the set is complete. A power cut exactly between two renames can leave files of both
  saves; such a project opens. On a drive without hard links (exFAT, FAT) the old file is renamed instead, so a
  power cut at that moment can leave one file only under its `.old.tmp` name; never the project file.
- *A file that cannot be read costs only its part.* The project opens without it, the message names it, and
  a save keeps the file and its entry (`apps/scancraft/src/unread.rs`), so it is back once it can be read.
  What the user makes anew in its place (a cleaning, a mesh) replaces it for good. An unread merged model or
  mesh whose passes change is outdated like a readable one: the message says that saving leaves it out, and Undo
  before the save keeps it. A pass is not continued while a
  record the capture would write anew cannot be read, and no unaligned pass takes the place of an unread reference.
- *Another project is never replaced without a question.* Saving a new project over an existing one asks;
  Save Anyway renames the other project's folder and keeps it (a bundle file is replaced, and the question
  says so). Recordings that a bundle leaves out are asked about before closing deletes them.
- *A capture is a step of the undo history* ("Scan Pass 2", "Continue Pass 1", `app_history.rs`), recorded
  when it starts and dropped when it caught nothing. Undoing it takes the pass (or the added frames) out,
  says so, and Redo brings it back. The added frames stay stored as discarded frames. An undone or deleted
  pass keeps its files in a project folder, a bundle saved afterwards leaves them out, and the project file
  lists its number (`deleted_passes`), so that its recording is not reported as "never saved".
- *Frames of different starts of the scan are never fused together.* Continue Pass on a pass with no kept
  frame, and the still-background notice when nothing is left, start a new one (`Tracker::mark_world_start`);
  its poses say nothing about the earlier frames. Every stored frame keeps the start it belongs to (pass
  field `frame_worlds`), and Restore is refused for a frame of another start than the kept ones. Undo gives
  the earlier start back; a Continue that stored nothing leaves the pass as it was (`app_history.rs`).
- *Results follow their passes* (`app_results.rs`). Deleting a pass, discarding or restoring frames,
  Continue, Include in Merge, the Merge weight, cleaning, aligning and scaling delete the merged model and
  the mesh made from the old state. The message names what went and why, and one Undo brings it back. The
  mesh remembers what it was made from (`settings.mesh_source`, and `passes` of its output record): while
  only the mesh is shown, Reconstruct and the point export take the same passes again. Passes that are not
  aligned are named in the card when they go in together with others.

**What a captured pass records about itself** (2026-11-28, `scancraft_io::capture`,
`apps/scancraft/src/capture.rs`), so it can be decoded, tracked, fused and compared again offline:

```text
pass-<id>/raw.bin          main wire stream (POP 4: the media packets as received, framing
                           u32 0x11223344, u32 length, packet; simulator: its own records);
                           since 2026-12-10 a chunked, compressed file, see below (older
                           plain files read as before)
pass-<id>/raw_rgb.bin      colour wire stream (POP 4: JPEG + u32 time stamp per packet)
pass-<id>/capture.json     capture record: app (version, git commit, dirty, profile, target),
                           device (vendor, model, firmware, transport kind, resolutions, IMU
                           mounting, serial only as a keyed hash, no IP), capabilities, scan
                           settings, app settings (depth window, point pitch, budget), tracker
                           settings, turntable (mode, filter settings, region found), calibration
                           file list, raw file names, log file name, and one entry per capture
                           session: start / end (UTC), continued / seeded / live AI, byte offsets
                           into the raw files, the session's scan settings, stream layout and the
                           control commands sent, recording statistics (bytes, dropped records,
                           most queued, errors), frame counts (received, skipped for newer,
                           paused, processed, without geometry, tracking, slow, lost, relocalised,
                           keyframes, fused points), events (exposure / gain changes, pause,
                           recording warnings)
pass-<id>/tracking.csv     one row per frame the live tracker processed: session, frame, device
                           ms, host ms, state, relocalised, inliers, RMS, visibility conflict,
                           keyframe, new / total points, pose (quaternion, translation), IMU
                           quaternion, processing ms
pass-<id>/calibration/     the calibration files the driver downloaded (POP 4: camparam.yaml,
                           Prgb.bin, Distort.bin, LC_RT.bin, camparam_blue/*; serial blanked),
                           and for laser passes the planes each session started with
                           (laser_planes-<session>.json)
pass-<id>/raw-<n>.bin      a continued session that could not append to raw.bin (its first
pass-<id>/raw_rgb-<n>.bin  recording was elsewhere): the session's own files, named by the
                           session's `raw_file` / `raw_rgb_file` in capture.json
```

Per session the record also says whether it recorded each stream (`recorded`, `rgb_recorded`),
its app settings (`settings`: a continued session can have another depth window) and for laser
lines where the planes came from (`laser_planes`). A replay gives each session only its own
bytes, a fresh pipeline with its own settings, and the pass's one tracker, as live. A new
recording never replaces a file that holds data, and a pass id whose folder exists on disk is not
used again. Writers flush whenever their queue runs empty; the capture files are written at the
start of a capture and every 30 s, so a recording survives a crash with what it needs. Staging
folders of a crashed, never-saved project are offered at the next start (Recover, Keep or Delete).

A Stop reaches `Capture::Idle` before the pass's scan worker has necessarily ended: the worker can
still be processing the frame it had queued (at most one), and that frame's row reaches
`tracking.csv` after the stop's own write. The worker therefore writes the pass's capture files
once more when it ends, and a save waits for the pass's worker (`worker::ScanWorkers`), so a saved
project never misses a row. A frame stream that ends without a stop (a device error, a dropped
connection) ends the capture from `DeviceEvent::ScanWorkerEnded`, which carries why the worker
ended (the stream closed, or the worker stopped for a reason of its own such as a poisoned tracker
lock), with an error status instead of leaving the interface "capturing" over a dead stream. The
app then tells the scanner to stop too: the last frames can arrive after the worker left, and on
the POP 4 a media session that only closed on the host side can stay open (HANDOFF §3). The pass
and its capture record are kept as after a stop. A worker that panics still frees its
`worker::ScanWorkers` entry and sends the event (a `Drop` guard), so a later save does not wait
for it and the interface does not stay "capturing". A Stop pressed while a capture is still
starting also stops the stream that start opens: the stop task can reach the device before the
start task, and one `ScanStopped` follows either way.

The raw files are recorded while scanning (compression threads and one writer thread, queue bounded at 192 MB of input; a full queue
drops records and counts them, it never blocks the stream: HANDOFF §3). They go into the project
folder, a bundle's working folder, or for a project not saved yet a staging folder under the
working-folder root that the first save moves into the project. They belong to the bundle item
"Raw stream recordings" (off by default in bundles; the Save card warns when a project has
recordings a bundle would leave out). `capture.json`, `tracking.csv` and `calibration/` are core
files (always saved and bundled). The project file gains `notes` and, in `settings`, the
processing parameters, the processing history (the steps of each session, oldest first) and the
build that saved it. Every addition is optional: older projects open as before, and the previous
build opens these projects (it keeps `notes` as an unknown field and ignores the new files; it
does not copy them when saving elsewhere). Replay: HANDOFF §4 "Replaying a pass".

### Track Again and Recover (2026-12-23)

"Track Again…" in the pass menu runs a recorded pass again from **every** recorded frame, with the
rules a new pass would get today, and offers the outcome beside the old one: Replace, Keep Both or
Reject. Code: `apps/scancraft/src/track_again.rs` (options, frame link, run, comparison),
`app_track_again.rs` (card, job, decision, recovery), `ui_track_again.rs`. Report:
`docs/reports/2026-12-23-track-again.md`.

- **Decoded as recorded, tracked as chosen.** The recorded settings pick the byte layout. Tracking
  mode, detail and depth window reach only the pipeline and the tracker (`ReplayTuning`). Without
  these hooks a replay is what it was.
- **Frame link.** The new run starts at the first recorded frame, so it has a frame of reference of
  its own. `frame_link` finds the motion most frames posed in both runs agree on (at least 10, more
  than half, within 2 mm and 1 degree) and moves stored frames, pictures and markers by it. The
  pass's placement, its live log and Continue stay valid. Without a link only Keep Both is offered,
  not aligned. On a stored marker map the link must be nothing.
- **Left out as live:** frames recorded during a pause, between two frames held for being too near,
  and between two that the object mask held. Every decoded frame is counted.
- **Unreadable frames.** The decoders pass over a damaged packet. When a session gives fewer frames than
  `records_written`, `unreadable_frames` reads it again and counts them; Replace is then not offered.
- **Motion.** The new pass gets the motion the run ended with. A crash record of an Auto capture that
  does not name the turntable yet is run with Auto again.
- **Never changed:** `capture.json` and `tracking.csv`. They stay the live scan's.
- **Not on a pass with an unread part** (a file of it that could not be read when the project was
  opened): the run would miss it, and a save would put the old file back over the new result.
- **Replace deletes what was made from the pass** (`passes_changed`): the merged model and the mesh of
  other passes stay. The automatic object is found again on the new points.

The pass record gains the optional field `tracked_again` (date, version, options, counts, how far
the poses moved, `unlinked`), `null` when Track Again did not make the surface. It and
`dense_marker_fusion`, `marker_line_pieces` and `track_basis` are written even when off, because a
missing field is carried over from the file being replaced.

**Recover** runs the same job on recordings without a pass: pass folders of an opened project that its
project file does not name, and the staging folders a crash left. A staging folder is renamed to this
process's id while it is read, so that another ScanCraft does not offer it for deletion. What becomes
a pass moves to the new tab's staging folder; everything else goes back under the old name. A
recording is never deleted here. Undoing Recover makes the recording one that was never saved again (not
a deleted pass: `Snapshot::recovered`), and quitting during a recovery leaves its folder for the next
start.

### Check Pass (2026-12-26)

"Check Pass…" in the pass menu, beside "Track Again…", runs the pass check (`scancraft-refine`) on a
finished Feature or Color pass's **stored frames**: it finds frames that stand at a wrong place, takes
out drift, or says plainly why it changed nothing. It never runs by itself and never changes a pass
without the user's yes. Code: `apps/scancraft/src/check_pass.rs` (the run on a copy, the refusal, the
saved record), `app_check_pass.rs` (card, job, decision), `ui_check_pass.rs`, `check_pass_tests.rs`.
Report: `docs/reports/2026-12-26-check-pass-button.md`.

- **The refusal is the library's.** The menu asks `check_pass_refusal` on every frame: cheap counts and
  flags only, no disk access and no tracker lock. The app adds only what it knows (project busy or a
  scan running, a result of Check Pass or Track Again waiting, an imported scan, no stored frames, a
  pass still being finished); the rules about the frames themselves come from the library's
  `refusal_facts` (frames placed by markers or laser lines, too few stored frames, saved without the
  empty-space views) and are not repeated in the app.
- **The run** is a background job on a copy of the stored frames, cloned under a brief lock; the
  tracker's lock is never held while it computes. Each frame's time and session come from the pass's
  tracking log, read the way `crates/scancraft-refine/examples/refine_pass.rs` reads it. The library's
  progress shows as a bar and one plain line, with Cancel; a panic in the check is caught and shown as
  a failed job with a message, not a hanging app. Closing the project, the tab or the app while it runs
  behaves as with Track Again.
- **The answer** uses `Report::summary()` and the group verdicts as its source. Nothing changed: one
  sentence that says whether the pass was **found good** (`Report::found_good`), **could not be
  judged** (`Report::judged`: a refusal — few frames that fit together, parts that contradict each
  other with no clear right side), or was **only partly checked** (`Report::partly_judged`: every
  frame fits its neighbours but some could not be checked against the rest, or the views are too
  sparse) — never "good" for the last two — and why, with only Close. Changed: how many frames moved and how far (median and largest, mm
  measured at each frame's centroid on the surface), how many are set aside as wrong, how many could
  not be checked, and the library's warnings. The view shows New / Before / Both as Track Again does;
  the buttons are **Use the Result** and **Reject** (no Keep Both).
- **One shared "a result waits".** While a changed result waits, the same things are blocked as for
  Track Again, through `result_waits` / `result_first` (which replaced the Track-Again-only copies),
  and the close and quit questions name it ("Check Pass — Use the Result or Reject").
- **Using it** is one undo step named "Check Pass". A **new** tracker is built from
  `report.apply(frames)` by the same `Tracker::from_keyframes` rebuild a reopen uses; the old tracker
  is never touched, so Undo gives the old pass back bit for bit. Frames set aside are marked
  discarded, so single ones come back in the frame list as today. The pass keeps its coordinates (the
  first good frame does not move; transform and alignment are untouched); cleaning, object choice and
  the table cut were made on the old surface and go, as Track Again's Replace does, with the toast
  saying "clean it again" when the pass had been cleaned. Colour pictures move with their frames (the
  sensor pose by that frame's pose change, the camera pose following from the camera's fixed place on
  the scanner); a picture whose depth frame is not a stored frame keeps its place, and the toast says
  how many. Markers stay: they belong to the pass's place, which does not move. The merged model and
  the meshes made from the old surface follow the existing rule for a changed pass (`frames_change`).
- **Never changed:** `capture.json` and `tracking.csv` (the live scan's; the check reads the log, never
  writes it), `live_mask.bin` (it holds no poses), `markers.json` (no frame attribution), `calibration/`.
- The pass remembers the check in the optional project-file field `checked_pass` (`PassMeta::pass_checked`:
  date, build, frames moved / set aside / not checked, median and largest mm), saved with the project.
  Older versions still open the project (the field is unknown to them and kept), and projects without
  it open as before.
- **Afterwards** these still work: save, close, reopen (the same surface and poses, byte for byte the
  same frames), bundle, Continue Pass, Track Again on a checked pass (its frame link compares the
  recorded poses with the poses the pass holds **now** — `RunInput::current_poses` — so with moved
  frames it still puts the new result where the pass is), and Check Pass again (it finds nothing to
  change, or says so).
- Script steps for `--auto`: `checkpass[:<id>]` (opens the card), `checkrun`, `checkcancel`,
  `checkview:<new|before|both>`, `usecheck`, `checkreject` (also `rejectcheck`), and the development
  aid `checkfault:<deg>` (turns the last third of the last pass's stored frames, in the tracker, the
  log and the pictures, so the check has a wrong group to find — for screenshots).

### Compressed raw recordings (2026-12-10)

**Why.** A POP 4 laser scan over USB runs at about 104 fps (device frame time 7000 µs) and each
frame is a YUY2 1280x1024 image of 2.6 MB: the raw recording came to about 280 MB/s, 13.4 GB in
48 s, and a laptop SSD dropped 92 of 5189 records. A laser frame is almost black (a few thin
bright lines, marker dots, sensor noise), so it compresses well.

**What is written.** `RawRecorder` (`crates/scancraft-driver/src/recording/`) compresses each
record with zstd level 1 on worker threads (default: half the logical processors, 2 to 4;
`SCANCRAFT_RECORD_THREADS=<n>`), puts the results back in order and writes them on the one writer
thread. The stream thread only queues a record, as before. A record is stored compressed **only
when that is smaller**; Wi-Fi QuickLZ / JPEG packets and the MJPG colour stream are stored as they
are (10 bytes of chunk header each, no compression time on the reading side). A new file is:

```text
8 bytes   8E 'S' 'C' 'R' 'A' 'W' 'Z' 01        file header (last byte: container version)
then one chunk per pushed record:
  u8   codec        0 = stored (payload is the record), 1 = zstd
  u8   flags        0
  u32  payload_len  little endian
  u32  record_len   the record's length once decoded
  ..   payload
```

The first byte is not ASCII and no wire stream starts with it (POP 4 packets start `44 33 22 11`),
so a reader tells the forms apart from the first 8 bytes. `SCANCRAFT_RECORD_COMPRESS=0` writes the
old plain form again. The code is `recording/container.rs`.

**Reading.** `container::RecordReader` (any `Read`) gives the plain byte stream of the driver's
records for both forms, bit-identical to what was pushed; a chunked file whose last chunk was cut
off (a crash) reads up to the last whole chunk; a damaged chunk header or a newer container version
is an error. `recording::open_span(path, start, len)` / `open_file` / `read_file` open a file or a
session's part of it. The replay (`apps/scancraft/src/replay.rs`), `offline::decode_recording*` (so
every analysis tool that passes a file or slice) and the simulator's decoder
(`mock::decode_recording`) all go through it, so old recordings on users' disks keep replaying.
Tools that read a recording as bytes use `recording::read_file`.

**Appending (a continued pass).** The form of an existing file is kept: a chunked file continues
with chunks (a half-written last chunk from a crash is cut off first, a warning in the log); a
plain file gets plain bytes again, never a header in the middle. A new or empty file is chunked; the file header is written with the first record, so a recording that never got a record is an empty file (0 bytes, `records_written` 0). A record over 1 GiB (the chunk limit) is dropped and counted.
Session byte ranges in `capture.json` stay file offsets: `start_offset` is the file size when the
session began and `start_offset + bytes_written` where it ended (a new file's 8 header bytes are
part of its first session), so a session's span starts and ends on a chunk boundary and the replay
needs no change in how it finds it.

**Counters.** `bytes_written` is, as before, the bytes written to the file (now compressed, headers
included: that is what the Save card shows as the recording's size and what the spans use). New
optional fields in `RecordStats` / the capture record's `recording` block: `bytes_in` (record
bytes of the written records), `records_compressed`, `compression_ratio` (`bytes_in /
bytes_written`) and `container` (`"chunked-1"` or `"plain"`). `bytes_dropped` and
`max_queued_bytes` count input (record) bytes, and the queue limit (192 MB) is on input bytes
that were pushed and not yet written, so a slow disk still drops records instead of blocking, but
only after the compression has had its say. Records written before this change have none of the
new fields and read as plain.

**Codec choice.** Measured here (6 logical processors, one thread, in memory, 12 synthetic
2.6 MB frames per row; `lz4_flex` 0.14 and `zstd` 0.14 from a scratch crate, not in the repo):

| frames | lz4_flex ratio | lz4 compress / decompress MB/s | zstd 1 ratio | zstd 1 compress / decompress MB/s |
| --- | ---: | ---: | ---: | ---: |
| laser, noise 0.7 | 2.32 | 470 / 1550 | 5.03 | 425 / 892 |
| laser, noise 1.5 | 2.08 | 635 / 1980 | 3.96 | 294 / 1126 |
| laser, noise 3 | 1.90 | 467 / 1830 | 2.97 | 285 / 1206 |
| all noise | 1.00 | 1590 / 4390 | 1.00 | 1980 / 4840 |
| bright full-field-like | 1.00 | 1350 / 4470 | 1.41 | 924 / 1258 |

lz4 is a plain LZ coder: it cannot use the sensor noise's skewed byte distribution, which is
most of what is left in a dark frame, so it stops near 2x where zstd's entropy stage gets 3-5x.
At the same CPU per byte that is half the disk traffic, which is the point (the disk is the
bottleneck). zstd (C library, builds with `cc`; the workspace already builds `libsqlite3-sys` the
same way for Windows, and it built on Linux here; **not built on MSVC in this sandbox**) was
chosen over the pure-Rust `lz4_flex`; the codec byte of a chunk leaves room for another codec.

**Throughput of the recorder** (`cargo run --release -p scancraft-driver --example record_compress
-- <folder> [frames]`, 60 frames per run, flat out, written to a tmpfs-like folder with a final
`sync_data`, so the disk was not the limit; MB/s is record bytes per second in):

| frames | ratio | 1 thread | 2 threads | 3 threads | 4 threads | 6 threads |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| laser, noise 0.7 | 5.01 | 475 | 925 | 1179 | 1503 | 1809 |
| laser, noise 1.5 | 3.94 | 441 | 772 | 1107 | 1509 | 1609 |
| laser, noise 3 | 2.96 | 327 | 580 | 886 | 1043 | 1201 |
| laser, noise 6 | 2.50 | 338 | 595 | 776 | 953 | 990 |
| all noise (worst case) | 1.00 | 1133 | 1105 | 1229 | 1215 | 1133 |
| bright full-field-like | 1.41 | 901 | 1416 | 1771 | 1384 | 1389 |

Paced like the USB laser scan (104 frames/s = 273 MB/s of input for 10 s, default threads = 3 on
this machine, same example):

| frames | compression | records dropped | most queued | ratio | MB/s written |
| --- | --- | ---: | ---: | ---: | ---: |
| laser, noise 1.5 | off | 0 | 3 MB | 1.00 | 257 |
| laser, noise 1.5 | zstd | 0 | 10 MB | 3.94 | 67 |
| laser, noise 6 | off | 0 | 13 MB | 1.00 | 257 |
| laser, noise 6 | zstd | 0 | 16 MB | 2.50 | 105 |

(The drive here keeps up with 257 MB/s, so the "off" rows show no drops either; on the user's
laptop SSD they did. What the table shows is that compression keeps up with the stream and
writes 2.4-4x less.)

So 2 threads reach 400 MB/s of input on every laser-like case and 280 MB/s (the 104 fps stream)
needs a bit under one core at noise 1.5; the written rate at that stream is then about 70 MB/s
(ratio 4) instead of 280 MB/s. The noise level of the real sensor decides the ratio and is the
unknown: the synthetic frames are a model (`recording/synth.rs`), not a capture, so check
`compression_ratio` in the next real recording's `capture.json`. Decompression is 700-1000 MB/s
per thread, so a replay is not slowed noticeably. Compression threads compete with the tracker for
processors on a laptop; the default of 2-4 keeps that to what the stream needs (idle threads cost
nothing).

Bundle (form B): `<name>.scancraftz`, a plain ZIP64 of the same layout, entries stored, the project file first and a manifest (`scancraft-bundle.json`: contents, size and SHA-256 per entry) last. Which items go in is a setting (`scancraft_io::bundle::BundleContents`, table in [open-issues.md](../open-issues.md) 4.1). A bundle is opened into a working folder (`scancraft_io::workdir`, a temporary form A under a configurable root) and saved back with unchanged entries copied raw from the old bundle. Lock files (`.scancraft.lock` in a project folder, `<bundle>.lock` beside a bundle) keep two apps from saving over each other. Code: `crates/scancraft-io/src/{project,bundle,workdir,lock,fsutil}.rs`.

In the app (`apps/scancraft/src/storage.rs`, `app_project.rs`): each tab's `ProjectInfo::store` holds its folder lock or its bundle's working folder. Open Project… takes a `.scancraft` file, a bundle or an older `project.json`; the Save Project card takes a **Name**, the folder to **Save in** and the form (**Save as**: project folder or bundle, one file) and saves under that name in that folder, and saving somewhere else moves the tab there. Closing a tab (and quitting) releases the lock and removes a bundle's working folder; at start, working folders a crash left with unsaved changes are offered for recovery (Open / Later / Discard). Bundle contents and the working-folder root are chosen in the Save card and kept in `%LOCALAPPDATA%\ScanCraft\settings.json`. `scancraft.exe <path>` opens a project; a second start hands its path to the running app (`single_instance.rs`), which opens it as a tab; the second start's other options (`--mock`, `--connect`, …) are not applied there but named in the running app's status bar. The installer registers `.scancraft` and `.scancraftz` for the user (double-click).

Sharing a project between computers (a network folder): a project whose lock names another computer is asked about on open, *Take Over* (only from the holder shown; never from a running ScanCraft on this PC) or *Open Read-Only* (a copy with no place on disk; a bundle is read through an unpacked copy, `workdir::UnpackedCopy`, kept while the tab is open so that Save to a new place brings its raw recordings and unknown fields along). A save over a project file or bundle that someone else saved since it was opened here asks first: *Save Anyway*, *Save As…* (both kept) or Cancel (the folder tab keeps its project file's size and time stamp for this, `project::check_unchanged`). Add Project takes bundles too (through the same temporary copy), and the app bar's Open / Add buttons have *Open Project Folder…* / *Add Project Folder…* on right-click, since the Windows dialog picks files or folders but not both. Fields of the project file this version does not know (a later version's additions) are kept on save (`ProjectFile::other`, `PassRecord::other`). A file a project names (keyframes, surfaces, outputs) must be a plain relative path inside its folder (`project::resolve`): a project or bundle from someone else never makes the app read files elsewhere or on a network share. A free name proposed for Save As… that someone takes before Save is never saved over: the next free one is proposed. Details and tests: [open-issues.md](../open-issues.md) 4.1, status 2026-11-27.

## 9. Implementation plan (parallel work)

Each item is owned by one agent in its own git worktree/branch. Shared interfaces (`SensorFrame`, depth-source and tracker traits, pass/project model) land first so agents build against them.

| Work package | Depends on | Device access |
|---|---|---|
| A. Session core: `SensorFrame`, traits, project/pass model, persistence, same-position passes | — | none |
| B. VCSEL Rapid: IR-pair stream, rectification, host stereo (GPU SGM) | A | recordings + short live tests |
| C. Hybrid HD: decode fmt 5 / type 10, stereo | A, B (stereo) | live format experiments |
| D. Laser lines (Cross, Single): 1280×1024 IR pair, blue calibration, line extraction, matching, triangulation | A; E for posed (moving) data | recordings |
| E. Marker + Global Marker tracking: IR LED, display type 6, dot detection, constellation tracking, marker map (stickers and marker blocks available) | A | recordings with markers |
| F. Colour: RGB stream, sync, extrinsics, vertex colours, texture; Color tracking | A | recordings |
| G. Gaussian splatting output | F | none (offline) |
| H. Multi-pass alignment (auto, point pairs, markers, global refinement) + merge + noise filter | A (E for markers) | none |
| I. Turntable capture (background removal, object-only tracking) + noise reduction (section 6) | A | recordings on the turntable |

Only one process may stream from the scanner at a time: live experiments go through a lock file (`%TEMP%\scancraft-scanner.lock`) and each mode agent works mostly from raw recordings made once per mode.
