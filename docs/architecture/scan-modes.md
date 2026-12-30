# Scan modes: what the POP 4 offers, what combines, what works

The one place to look for "which modes exist and what state are they in". Details per mode live
in `docs/protocol/` (`modes.md` is Revo's full catalogue, `device-internals.md` the device side).
Status as of 2026-12-17, firmware v5.3.99. Static-scene numbers come from
`examples/mode_check.rs` (2026-11-10 desk scene: box on a marker turntable, ~280 mm; the
2026-12-07 Wi-Fi rerun; the USB tables of 2026-12-04..11). What was scanned with a moving scanner
is in §3 "With a moving scanner" and §4a.

## 1. A scan is four independent choices

| Choice | Code | Options on the POP 4 |
| --- | --- | --- |
| **Light source**: what lights the scene and how depth is obtained | `LightSource` | Full-field HD, VCSEL Rapid, Hybrid HD, Cross Lines, Single Line |
| **Tracking**: how frames are aligned to each other | `TrackingMode` | Feature, Marker, Global Marker, Color |
| **Object preset**: exposure, gain, depth window, filtering | `ObjectType` | Normal, Dark, Face, Shiny, Outdoor (per light source) |
| **Colour**: record the RGB camera for vertex colours / texture / splats | `ScanConfig::color_texture` | on / off (always on with Color tracking); Hybrid HD + Feature on a turntable also reads the turn from the pictures |

Light source and tracking are *not* freely combinable. The device (Revo's parameter table for
model `0E1`) defines the valid pairs, and `pop4_modes()` in
`crates/scancraft-driver-revopoint/src/modes.rs` mirrors them. The UI only offers valid pairs.

One pass uses one combination (see `scan-sessions.md`); a project can hold passes made with
different combinations and align them afterwards.

### Where the modes are chosen (2026-12-10)

The **Scan Setup** dialog (`apps/scancraft/src/ui_setup.rs`) lays the choices out as rows of
tiles: 1 Tracking, 2 Scan mode (the light source), 3 What you scan (the object preset: Everyday
object, Dark / black, Shiny / metal), then Detail and Motion, then Extras. A tile greyed out gives
its reason and the one fix ("Switch to Marker tracking"); picking a fitting tile moves the other
two choices to a combination the scanner can scan, and a notice says what moved
(`scan_modes::reconcile_after_change`: keep the changed field, then as many others as possible,
then tracking, scan mode, object in that order). The texts on the tiles come from the driver
(`ModeInfo`, `scancraft-driver/src/mode_info.rs`; the POP 4's in `mode_texts.rs`), not from the app.
**Shiny / metal is selectable** for Cross Lines and Single Line with Marker or Global Marker (and
Cross Lines with Color or Feature), because `pop4_modes()` marks `Reflective` available and the combination
table restricts it; Full-field HD, VCSEL and Hybrid refuse it with a reason. Laser-line tiles
print no frame rate (it is being raised, `SCANCRAFT_LASER_FRAME_US`). Modes not scanned with a
moving scanner yet carry a "Handheld untested" badge.

## 2. Light sources

| Light source | Runs on its own? | Depth computed | Stream (fmt / type, media) | What it is for |
| --- | --- | --- | --- | --- |
| **Full-field HD** | yes | on the scanner | 3 / 4, `camera_id=21`, 640x512 | default: fine structured light, best detail, 250–500 mm |
| **VCSEL Rapid** | yes | on the PC (stereo on the dot pattern) | 1 / 2 at 640x1024, `camera_id=33&type_id=20` | fast capture, larger range (200–600 mm, up to 800), dark objects, outdoors |
| **Hybrid HD** | yes: it *is* the combination of both projectors | on the PC (dots + stripes) | 5 / 10, `camera_id=33&type_id=21` | Full-field detail with the dot projector's robustness, 200–600 mm |
| **Cross Lines** | needs Marker, Global Marker, Color or Feature tracking | on the PC (line triangulation) | with Marker / Global Marker: 1 / 2 at 1280x1024, `camera_id=33&type_id=20` (raw IR pair); with Color or Feature, v5.3.99: 7 / 4 at 1280x1024, `type_id=22` (lines + dots) | shiny metal, dark surfaces |
| **Single Line** | needs Marker or Global Marker tracking | on the PC | 1 / 2 at 1280x1024 | deep holes, grooves |
| Parallel Lines | — | — | — | not on the POP 4 |
| Auto Turntable | — | — | — | Full-field driven by the Bluetooth turntable; not implemented |

Revo Scan 6's 2026-12-15 USB SDK log shows `0x707 200 600` for every Hybrid HD start with
Feature or Color tracking. ScanCraft uses that window for the Hybrid device presets, Scan Setup
and the default host stereo search. The prior 250–500 mm window clipped the owner's box at
210–260 mm. Hybrid HD with colour (Color tracking, or Feature with Record colour since
2026-12-30) also uses the white fill sequence observed in the SDK log.
See the [Hybrid HD capture report](../reports/2026-12-15-hybrid-color.md).

"Combined" light sources are therefore two cases: Hybrid HD (dot projector + stripe projector in
one frame) and, since firmware v5.3.99, Cross Lines (blue lines + dot projector in one frame, so
the dots can carry tracking while the lines carry the surface).

## 3. Valid combinations and their state

✔ = works end to end on the device (frames, geometry, static tracking). ◐ = the scanner side
works (lines lit, line geometry per frame); host-side tracking is not reliable yet. sim = built
and tested on the simulator only, not yet run on the scanner. — = not a valid combination on the POP 4.

| Light ↓ / Tracking → | Feature | Marker | Global Marker | Color |
| --- | --- | --- | --- | --- |
| Full-field HD | ✔ | ✔ (Normal only) | ✔ (Normal only) | ✔ |
| VCSEL Rapid | ✔ | — | — | ✔ |
| Hybrid HD | ✔ | — | — | ✔ |
| Cross Lines | sim (lines + dots stream, [report](../reports/2026-12-27-cross-lines-feature.md)) | ✔ | ✔ | ✔ (lines + dots stream) |
| Single Line | — | ✔ | ✔ | — |

Object presets: Full-field Normal / Dark / Face; VCSEL Normal / Dark / Face / Outdoor; Hybrid
Normal / Dark / Face; lines Normal / Dark / Shiny / Outdoor.

### Measured (2026-11-10, 40 frames each, static scene)

| Combination | Frames | Depth coverage | Points / frame | Tracking (lost) | Notes |
| --- | --- | --- | --- | --- | --- |
| Full-field + Feature, Normal | 12.8 fps | 31.8 % | 97k | 0 | |
| Full-field + Feature, Dark | 12.2 fps | 34.6 % | 104k | 0 | |
| Full-field + Marker | 12.6 fps | 31.8 % | 97k | 0 | every second frame repeats the IR pair and is skipped |
| Full-field + Global Marker | 12.8 fps | 31.8 % | 97k | 0 | two-step workflow built 2026-12-09: simulator and one offline replay of a USB pass, no live test (§4 item 5, §3 "Over USB") |
| Full-field + Color | 13.6 fps | 31.8 % | 97k | 0 | colour image on 35 of 40 frames |
| VCSEL + Feature, Normal | ~10 fps | 38.5 % | 126k | 0 | 24 ms stereo per frame since the coarse-to-fine matcher |
| VCSEL + Feature, Dark | stereo-limited | 42.9 % | 140k | 0 | first frames before the setup are dark |
| VCSEL + Color | stereo-limited | 38.5 % | 126k | 0 | colour on 34 of 40 |
| Hybrid + Feature | ~8 fps | 29.5 % | 97k | 0 | 57 ms depth per frame since the coarse-to-fine matcher (coverage then ~22 %, without the old background noise) |
| Hybrid + Color | stereo-limited | 29.5 % | 97k | 0 | colour on 35 of 40 (after the newest-frame hand-off fix) |

(`mode_check` computes the geometry twice per frame, so its ms/frame is about double the app's.)

### With a moving scanner (state 2026-12-17)

Everything above is a static scene. What has been scanned with the scanner moving or the object
turning, from the dated reports:

| Combination | Moving-scanner result |
| --- | --- |
| Full-field HD + Feature | hand-held over Wi-Fi on the older firmware v5.3.94 (2026-11) only; **not** scanned moving on v5.3.99 or over USB |
| Full-field HD + Marker | **USB hand-held on v5.3.99, 2026-12-11** ([report](../reports/2026-12-11-ff-marker-quality.md): median 0.32 mm from a laser reference after the timing fix) |
| Cross Lines + Marker | six-pass real scan 2026-12-12, hand-held and on a turntable ([report](../reports/2026-12-12-codex-feedback.md)); fixes since are checked by replays |
| Hybrid HD + Color | **hand-held over USB 2026-12-26**: works, comes back after a loss; clouds rough, dark paint missing, both worked on since ([report](../reports/2026-12-26-hybrid-quality.md)). The object turned by hand: [report](../reports/2026-12-26-hand-turned-ai-mask.md) |
| Hybrid HD + Feature | **hand-held over USB 2026-12-26**: as with Color |
| Cross Lines + Feature | simulator only (2026-12-27, [report](../reports/2026-12-27-cross-lines-feature.md)); not run on the scanner |
| all others (VCSEL Rapid, Single Line, Cross Lines + Color, Full-field + Color, Global Marker with a real map) | not scanned with a moving scanner; "Handheld untested" in Scan Setup |

### Wi-Fi regression check (2026-12-07, branch `agent/usb-modes`, USB cable unplugged)

`mode_check` over Wi-Fi on the current code, General preset unless said otherwise, 40 frames
(lasers 100). Another PC and scene than 2026-11-10: the marker turntable turning, so depth
coverage and points per frame are not comparable with the table above (Full-field gives the same
2.6 % over USB on this scene). A Full-field health check after every VCSEL, Hybrid and laser run:
all 14 passed (20 of 20 tracked), so Full-field after VCSEL is fine over Wi-Fi too.
Logs: `<data>/eval/2026-12-07-wifi-matrix/`.

| Combination | Frames | Geometry | Points / frame | Tracking (static check) |
| --- | --- | --- | --- | --- |
| Full-field + Feature, Normal | 12.6 fps | 40/40 | 7.3k | 40 tracked |
| Full-field + Feature, Dark | 12.5 fps | 40/40 | 13.9k | 40 tracked |
| Full-field + Marker | 12.7 fps | 40/40 | 6.9k | 20 tracked (every second frame repeats) |
| Full-field + Global Marker | 12.7 fps | 40/40 | 7.0k | 20 tracked |
| Full-field + Color | 14.0 fps | 40/40 | 7.3k | 40 tracked, colour 33/40 |
| VCSEL + Feature, Normal | 10.7 fps | 40/40 | 15.8k | 40 tracked |
| VCSEL + Feature, Dark | 10.9 fps | 40/40 | 25.0k | 5 tracked, 35 lost (turning object fills more of the view) |
| VCSEL + Color | 10.5 fps | 40/40 | 20.7k | 40 tracked, colour 34/40 |
| Hybrid + Feature | 12.2 fps | 40/40 | 19.9k | 40 tracked |
| Hybrid + Color | 11.3 fps | 40/40 | 22.5k | 40 tracked, colour 19/40 |
| Cross Lines + Marker | 25.7-27.2 fps | 35/100, 67/300 | 160-200 | 95 %, 295/300 tracked |
| Cross Lines + Color | 18.5 fps | 80/100 | 185 | 95 tracked, colour 94/100 |
| Single Line + Marker | 30.4 fps | 97/100 | 165 | 94 tracked |

Frame rates match or beat 2026-11-10. Cross Lines + Marker has line geometry in only ~20 % of
frames on this scene; `origin/dev`'s build gives the same (34/300) and tracks only 29 of 300
there, so it is not a regression of this branch (which tracks 295 of 300 through the pose-led
path). Neither the frame time (33000 instead of 11000: 40/300) nor fresh online planes (57/300,
but 490 points per geometry frame instead of ~180) change the share; the plane cache of this PC
holds 5 cross planes, calibrated over USB on 2026-12-04. Open: why most cross frames give no
geometry on this scene. **2026-12-08:** that 5-plane set was collapsed (really 2 planes) and paired
most lines wrongly; it is now rejected and marker passes recalibrate the full fan
([report](../reports/2026-12-08-laser-planes-usb.md)). The Wi-Fi share has not been measured again.

### Over USB (state 2026-12-11)

What `pop4_modes_usb()` offers over the USB link and what was measured there
(`docs/protocol/captures/2026-12-04-usb-modes.md`, section in brackets; `mode_check` live,
General preset, static scene unless said otherwise). Shell commands go over the HID interface
since 2026-12-07 (`docs/protocol/captures/2026-12-07-usb-hid-commands.md`, "HID §n" below); the
laser modes ran live in the app there with Stop, Continue and a second pass on a rotating
turntable (HID §7) and are offered; `modes::USB_AWAITING_LIVE_CHECK` is empty.
`SCANCRAFT_EXPERIMENTAL_MODES` still starts VCSEL for checks. The same table decides which streams
the USB transport opens (`modes::usb_refusal`). UVC format per stream: `usb/frames.rs::uvc_format`.

| Combination | Offered over USB | Measured over USB |
| --- | --- | --- |
| Full-field + Feature | yes | Y16 640x1024, 12.2-12.6 fps, tracked (§1, §2) |
| Full-field + Color | yes | 14.6 fps, colour 23/30, 30/30 tracked (§3) |
| Full-field + Marker | yes | 12.6 fps, 0 lost (phase 3, `2026-12-03-usb-phase3.md`); handheld 2026-12-11: depth lags the marker pose by ~16 ms and the plain fusion stacked frames into a 1 mm band, fixed by placing depth at IR + 16 ms and averaging along the normal (median to the laser surface 0.92 -> 0.32 mm, [report](../reports/2026-12-11-ff-marker-quality.md)) |
| Full-field + Global Marker | yes | not run live; offline 2026-12-11 the USB Full-field + Marker pass replays through both host steps: map capture 83 markers (refine 0.17 -> 0.10 mm), step 2 tracks the same frames as Marker (403 of 806, the other half are repeated-IR frames), median 0.12 mm / max 4.6 mm from the Marker poses (`replay.rs` test `global_marker_steps_replay_on_a_usb_full_field_marker_pass`) |
| Hybrid + Feature | yes | Y16 640x2560, 10.6 fps processed, 40/40 tracked (§2); the device itself delivers ~21 fps over USB (47 ms counter steps in the 2026-12-04 recording, as Revo's 21.2 fps, HID §9.2): the 10.6 fps is host time per frame. Revo's USB start sequence behind `SCANCRAFT_USB_HYBRID_REVO=1` (not run) |
| Hybrid + Color | yes | 9.8 fps, colour 25/30, 30/30 tracked (§3) |
| VCSEL + Feature / Color | **no** | Revo opens VCSEL over USB as `PAIR` 640x512 = UVC YUY2 640x512 and gets 19-21.5 fps (HID §9.3); decoder with stereo / one-camera check behind `SCANCRAFT_USB_VCSEL_PAIR=1` (2026-12-11, not run live). Live in the app over HID (HID §7) on the slot format: ~1.9 fps, stereo geometry in every frame (25-31k points in `mode_check`); too slow for a moving scene. After a VCSEL run Full-field needs `0x3001 6` (sent since, HID §6). Earlier: Y16 640x1024; after the first frame an empty plane pair, then the lit pair rectified by the device (§2). Decoded since 2026-12-06 (`media::slot_pairs`, no second rectification): the 2026-12-04 recording (60 frames) replayed with `examples/vcsel_replay.rs` gives geometry in **60/60** frames (~16k points, all tracked; the old decoding 1/60). But the device sends a new image only every 1.1 s, each twice (34 different images in 28 s; counter steps 400 / 700 ms), so it stays off until a live run and a faster format. VCSEL + Color never run |
| Cross Lines + Marker | yes | YUY2 1280x1024 (raw pair), 16.1 fps, 294/300 tracked, 4 Idle at fill LED 120 (§8); app, rotating turntable: 99 % / 98 % tracked, pose turns with the table (HID §7); 12/12 repeated starts clean over HID (HID §3). **Line geometry was wrong until 2026-12-08** (collapsed plane cache, tracking-only checks); fixed, replay median 0.21 mm from Revo ([report](../reports/2026-12-08-laser-planes-usb.md)); live check open |; **2026-12-10:** 7000 µs (~104 fps) runs a single capture cleanly, but the second laser start of a session at 7000 hung the scanner (HID dead until a power cycle), so the USB default stays 33000 and `SCANCRAFT_LASER_FRAME_US=7000` is a test switch for one capture per power-up (`streams/laser.rs::laser_frame_us`)
| Cross Lines + Global Marker | yes | app, rotating turntable: 98 % tracked both passes (HID §7; phase 1 only, as over Wi-Fi) |
| Cross Lines + Color | yes | app over HID: ~14 fps, 100 % "tracked" but against the static desk (HID §7); earlier Y16 2560x1024 (lines + dots); live 297/300 tracked at `0x910 10000` (§7); the USB default is now 33000 (70 ms frame time, healthy, replay 233/302 tracked, §6-§7), see `streams/lines_dots.rs::FRAME_US_USB` |
| Cross Lines + Feature | yes | not run live. Sends the requests of Cross Lines + Color, with Record colour on also its colour stream (since 2026-12-27, for Continue Pass; [report](../reports/2026-12-27-cross-lines-feature.md)) |
| Single Line + Marker | yes | app, rotating turntable: 98 % / 97 % tracked (HID §7); earlier: line geometry in 270/300 frames live at fill LED 38; live tracking stayed Idle under the old start rule, replay with the pose guard 674 fixed poses, max 1.1 mm (§8, §8a) |
| Single Line + Global Marker | yes | app, rotating turntable: 97 % tracked both passes (HID §7) |

Full-field HD over USB (2026-12-11, report `docs/reports/2026-12-11-usb-missing-modes.md`): about
12.5 fps is the device's own rate over USB (Revo 11-12.5 fps, HID §9.1), half of those frames
repeat the IR images. Exposure: by default the preset's `0x911 3000` / gain 1 holds the whole pass
and the sliders apply at the next start. Revo sends its exposure writes into the running USB
stream over HID with no wedge (HID §9.1); ours do the same behind `SCANCRAFT_USB_LIVE_EXPOSURE=1`
(not run live), only in Revo's 3000-5100 µs, only the exposure (gain waits for the next start) and
only in plain Full-field (Feature / Color; Marker passes wait for the next start, since Revo's
`0xb07 0` would turn the marker light off). On the user's 2026-12-11 passes the depth coverage rose with the IR brightness in
the morning (correlation +0.62, IR mean 18) and fell with it in the evening with the room lights
on (-0.68, IR mean 19-45), with < 0.5 % saturated pixels: the room light washes the pattern out,
so a coming auto exposure steers by depth coverage (`streams/ff_exposure.rs`, draft, not wired).
For a dim room the Dark preset (Feature / Color only; Revo has no Dark with Marker) is the first
thing to try: over Wi-Fi it gave twice the points per frame on a dim scene at 12.2-12.5 fps.

Over USB the laser exposure stays at the preset (auto exposure off: a control query during a
laser stream wedged the scanner, §6). Not measured over USB: Dark / Reflective / Outdoor presets
of the laser modes, Full-field and Hybrid Dark / Face, Color / Feature tracking with a moving
scanner (the turntable runs move only the object).

Not yet verified with a moving scanner: VCSEL, Single Line, Cross Lines + Color, Cross Lines +
Feature (simulator only so far), Full-field + Color and Full-field + Feature on v5.3.99 (see
"With a moving scanner" above); the Face / Outdoor presets are untested.

## 4. What is still open

1. **Laser lines (Cross, Single).** Work with Marker and Global Marker tracking since
   2026-11-10: the marker tracker now detects the dots in the raw laser frames and carries the
   pose (static scene: Cross 60/60 frames tracked at ~1,200 line points per frame, Single 60/60 at
   ~220). The Dark preset works too (marker light raised). Cross Lines + Marker has been scanned
   with a moving scanner (2026-12-12); Single Line has not. Plane calibration: the full cross fan
   is calibrated from marker passes since 2026-12-08, and the factory model `metroExtra.bin`
   (decoded 2026-12-10) pairs the lines by default without any calibration (checked on replays,
   not yet live; `SCANCRAFT_LASER_PAIRING=planes` switches back,
   `docs/protocol/laser.md` §4). Cross Lines + Color runs on the combined lines + dots stream (format 7)
   since 2026-11-10: tracking on the dots, model from the lines (86/86 static frames). Cross Lines +
   Feature (2026-12-27) runs the same stream and start sequence without the colour camera, tracking
   on the geometry of the dots alone — simulator-tested, not yet run on the scanner
   ([report](../reports/2026-12-27-cross-lines-feature.md)). `docs/protocol/laser.md`.
2. ~~Stereo speed~~ improved 2026-11-10 with a coarse-to-fine matcher (`scancraft-stereo/src/hier.rs`:
   SGM at half resolution, then a +-3 px search at full resolution). VCSEL: 148 ms -> 24 ms per
   frame, same agreement with the device's Full-field depth (MAD 0.28 mm, 96 % within 1 mm),
   coverage 24.8 % -> 23.1 %. Hybrid: 210 ms -> 57 ms with the fringe-phase refinement kept, same
   local noise (0.2 mm), and far fewer random mismatches in the background (its lower coverage
   number is that noise disappearing). Live: VCSEL ~10 fps, Hybrid ~8 fps. A GPU matcher is no
   longer needed for usable rates; the remaining Hybrid time is phase maps and filtering.
3. ~~Hybrid + colour pairing~~ fixed 2026-11-10: the driver handed a slow consumer the oldest
   waiting frame, whose colour partner was already gone; it now hands over the newest.
4. **IMU.** Off on firmware v5.3.99 (the scanner reports status 0, also to Revo Scan). Tracking
   works without it but loses the motion prior.
5. ~~**Global Marker workflow**~~ built 2026-12-09 (simulator and one offline replay of a recorded USB pass on 2026-12-11, no live scanner test yet):
   Capture Marker Map / Import Revo Markers… keep a marker map in the user's library; Global
   Marker captures track against the chosen map and share its frame without Align
   (`docs/reports/2026-12-09-global-marker-workflow.md`). The **Auto Turntable** light source is
   not built.
6. **Handheld tests** of VCSEL, Single Line, Cross Lines + Color, Cross Lines + Feature,
   Full-field + Color and
   Full-field + Feature on v5.3.99; Hybrid HD + Feature and + Color need a retest after the
   2026-12-15 tracking gates (§3 "With a moving scanner").

The scanner's **+ / −** buttons step the setting **M** chose, by default what captures the points
(the laser exposure `0xb08` in the laser modes: live on Wi-Fi except Cross Lines + Color / Feature, at the next start over USB; the
exposure in the others). The exposure steps in every mode whose exposure the Camera View
can change (Full-field HD over USB at the next start; Full-field HD, VCSEL and Hybrid HD on Wi-Fi
during a capture, measured only in Full-field HD); in the modes that keep their preset (over USB
VCSEL and Hybrid, on both links the laser modes, whose exposure the laser auto-exposure sets)
they only say so (`docs/protocol/frame-header.md` §4).

## 4a. Motion: Handheld, Turntable, Auto

Scan Setup's **Motion** choice tells the tracker whether the scanner moves round a still object
(Handheld), the object turns on a turntable in front of a still scanner (Turntable), or ScanCraft
decides (Auto). Source: [turntable-markers](../reports/2026-12-12-turntable-markers.md),
[turntable-crop-keep-part](../reports/2026-12-14-turntable-crop-keep-part.md),
[turntable-feature-color](../reports/2026-12-14-turntable-feature-color.md),
[turntable-fix2](../reports/2026-12-14-turntable-fix2.md),
[codex-feedback](../reports/2026-12-12-codex-feedback.md).

- **Marker and Global Marker with stickers on the turntable and on the table** keep two rigid
  sets: a static scene map (the table's stickers, drawn as blue squares in the Camera View) and
  the object's map. Geometry only seeds the split; motion over a long baseline decides
  (`scancraft-markers/src/split.rs`). Simulator, 0-26 table stickers, scanner on a tripod or held:
  every turntable marker case 0.16-0.62° / 0.9-3.3 mm from the truth with no bad frames, maps of
  8-15 turntable markers and at most 2 others (before: stuck up to 176° off with table stickers,
  in Full-field and in the Cross Lines stand-in). A hand-held orbit over a still marker set never suggests Turntable.
- **Auto** on a marker mode: repeated two-group evidence rolls the current capture back and
  continues as Turntable (the switch time is saved with the pass).
- **Laser crop** on a turntable follows the part and never cuts part surface; some table or
  turntable points may stay in the result (Clean removes them).
- **Feature and Color tracking** on a turntable crop in the object's frame and match colour
  features only on the object, also when the scanner is held by hand; with no confident support
  plane the pass keeps the whole scene ([hybrid-color](../reports/2026-12-15-hybrid-color.md)).
- **Colour-geometry switch (version 4 for new passes since 2026-12-28)**: on plain Color turntable passes,
  `PipelineOptions::colour_geometry` can anchor the colour tracker's keyframes at the colour
  proposal instead of the final ICP pose (with forced keyframes below the inlier floor spaced by
  a minimum step) and drop colour features on depth edges — `ColorTrackerConfig::colour_geometry()`.
  New Color turntable passes record the version they ran with (`capture.json` settings
  `colour_geometry_version`: 0 or absent = off, 1 = the two rules above, 2 = these and the joint fit of
  colour and shape, 3 = 2 with pictures without usable print placed by shape alone, 4 = 3 with that ending once colour has led the pass, unless the part's shape holds its turn (a jar: dropped, a controller: goes on; once lost, only colour brings the pass back), and two
  agreeing pictures bringing the joint fit back where no motion is known; new passes and Track Again use 4: `worker::COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES`;
  the joint fit is on by the owner's decision, version 4 follows a review and was checked on the simulator and on ten recorded turntable passes, not yet on the scanner), and a replay maps the recorded version back to the same options, so old passes replay bit-identically;
  `--replay-pass ... --colour-geometry <spec> --colour-diag <csv>` overrides both. Marker, laser and
  DotsPose (Cross Lines + Color) passes never see it. **Feature passes on a turntable with Hybrid HD and Record colour run
  the same joint fit since 2026-12-30** (`scancraft_pipeline::feature_with_pictures`; their pictures are lit since the lamp
  change of that day) and record the version too; handheld, in Full-field HD (unlit pictures), without Record colour, while a
  continued pass finds its place, with Only the Object and where the platter is found, a Feature pass is the shape alone as
  before ([feature-pictures](../reports/2026-12-30-feature-pictures.md)). State: simulator
  ([colour-geometry-s1](../reports/2026-12-21-colour-geometry-s1.md)) and, on 2026-12-22, replays
  of ten live turntable passes. Off: identical to the code before it on all ten. On: no Color pass
  loses a frame, and the median object error against the true platter angle falls or stays on all
  five (26.2 -> 4.7, 14.8 -> 3.9, 7.4 -> 2.4, 3.4 -> 2.8, 2.1 -> 2.1 mm; report section 13). Versions 2 and 3
  on the five Color passes: 95 % position error 4-65 mm -> 0.6-2.3 mm against the stickers, no picture lost
  ([turntable-firm](../reports/2026-12-28-turntable-firm.md)). Five passes without usable colour (recorded in Feature,
  white light off): version 2 loses nearly every picture, version 3 none, as evenly as Feature. Only Hybrid HD was measured on recordings; not yet
  scanned live with either.
- **State:** simulator and replays of the six-pass scan of 2026-12-12 (hand-held and turntable);
  the turntable-markers report used no scanner. A live check with markers on both turntable and
  table is open (report §6).

## 5. How a mode is started (all modes, driver `device.rs::start_stream`)

close streams → display geometry → output format → open media stream → `set_trigger_mode=0` →
wait for the first frame → the mode's DSP messages (`streams/<mode>.rs::configure`, in Revo Scan's
order). Stop: `0x483`, laser diodes / IR LED / white LED off, `close_stream_all`, then drop the
connection. Why this order and no other: `docs/protocol/device-internals.md` §3.
