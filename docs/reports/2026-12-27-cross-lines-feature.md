# Cross Lines + Feature: scanning with the laser cross without stickers

2026-12-27, agent pool branch `agent/j-20261227-095445-d2bd` (base `agent/combined-1227`).
Cross Lines + Feature scans with the laser cross and no stickers: the same lines + dots stream
(format 7) as Cross Lines + Color, tracked on the **geometry of the dot pattern alone**
(`DotsPose::new(lo, hi, false)`), without the colour camera. Revo Scan does not offer this
combination; ScanCraft does.

## 1. Driver: the mode, the stream, the start sequence

- `pop4_modes()` offers Cross Lines + Feature with the General, Dark, Reflective and Outdoor
  presets (the same presets as Cross Lines + Color); over USB the combinations carry over
  (`pop4_modes_usb_for` derives from `pop4_modes`), with the laser modes still gated on the HID
  command route as before.
- `streams::kind()` maps (Cross Lines, Feature) to `LinesWithDots`, the same format-7 stream as
  Color; `layout_for` gives `DotsAndLines`. The USB stream check follows the table
  (`usb_refusal` opens the layout for the new combination).
- **Start sequence finding.** The depth start of Cross Lines + Feature is **byte for byte the
  start of Cross Lines + Color**: the format switch and all 13 DSP messages (including
  `0x3001 14`, `0xb1b 170`, `0xb08 950`, `0xb04 1`) are identical — verified by regenerating the
  request-sequence fixture (`tests/fixtures/request_sequences.txt`, 28 new Feature sections) and
  diffing it against the Color sections. The only difference in the start is the Wi-Fi white fill
  (`0xb03 1` / `0xb02 0` / `0xb12 255`), which Feature always skips: it lights the scene for the
  colour camera, and Cross Lines + Color over USB already runs the same stream without it
  (healthy in every run, capture note 2026-12-04 §7), so the depth start does not depend on the
  colour stream. No new command was needed or invented. The RGB stream and the pictures follow
  the Record colour setting exactly as in Color: over Wi-Fi they are recorded when the user asks
  for them (on by default, without the fill). Over USB this mode sent no colour at all at first;
  since the evening of 2026-12-27 it follows the setting there too, because Continue Pass needs the
  pictures (last section, "After its review"). Stop is the same close sequence as
  Color.
- Exposure: `lines_with_dots()` in `device.rs` now covers Color **and** Feature, so the laser
  exposure applies at the next start (not live) and there is no auto-exposure — the same rules as
  Color, because it is the same stream.
- Auditing every (Cross Lines, Color) and Feature match found one pre-existing design-only helper
  that counted Feature as a plain-stream mode: `streams/laser.rs::usb_restart` (the
  `SCANCRAFT_USB_LASER_KEEP_OPEN` switch, not wired into the device yet). It now excludes Feature
  like Color — both run on the lines + dots stream, which always gets a full restart — with test
  assertions for both directions.

## 2. Pipeline: the Feature arm and every "how is this pass placed" answer

- `pipeline_with` builds the Feature arm of Cross Lines as `DotsPose::new(lo, hi, false)` — the
  dot pair tracked by geometry alone, the model fused from the laser lines, the dot window
  clipped to the VCSEL range exactly as the Color arm. `DotsPose::is_colour()` is false for it,
  so every colour-only path stays off automatically.
- Fusion of the lines: unchanged pose-led fusion (`register_pose_led`); a frame that is not
  placed adds nothing (tested: the gap frames fuse nothing).
- Lost frames: a frame without a dot pose reports Lost, not "Tracking" (`skip_frame_as_lost`).
- Turntable / Handheld / Auto motion: `update_motion` defaults Feature to handheld (Auto is
  marker-only), the user can pick Turntable; the turntable filter is built for Feature exactly as
  for Color (`init_frames = 1`, `require_visible_support`). See open issues for what the
  simulator shows on a turntable.
- Continue Pass: did not locate for dot-tracked Cross Lines (both Feature and Color) — the
  continued pass could not find its place in the sparse line model and fused nothing meanwhile (open
  issue 5, "After the review" F3). Fixed the same day: "Continue Pass finds its place".
- Track Again: `session_tracking` offers (Cross Lines, Color | Feature) as changeable — a Color
  recording can be tracked again as Feature, a Feature recording as Color **only when it holds
  pictures and the colour calibration** (the existing `colour` / `colour_calibration` gates);
  tested in `track_again_offers_the_tracking_modes_the_recording_allows`.
- Replay of a recorded pass: `decode_recording` takes the stream from `streams::for_config`, so a
  Feature recording decodes as lines + dots; the pipeline is the same one as live.
- **Live AI mask: not possible for Cross Lines** (either tracking) — the laser lines give no
  depth image to cut. The generic refusal answers it ("Cross Lines gives no depth image to cut"),
  now also tested for Feature (`live_ai.rs`); Track Again's "Track only the object" is refused the
  same way (`can_follow_object`).
- Check Pass: refused for laser passes by mode in the app (`check_pass_refusal`: "This pass is
  laser lines placed by the dots or the markers, not by shape: the check cannot judge it"), and
  independently by the library's stored-frame rule (pose-led frames are not keyframes).
- Laser plane calibration (review F1, fixed after the first review): stored planes are used
  automatically. **Without them a dot-tracked Cross Lines pass gives no line points at all** —
  `LaserPlanesChoice::StoredOnly` / `LaserPlanes::require_stored_planes()`: no online calibration
  from its own frames, nothing saved to the per-scanner cache, the session records no planes (so
  a replay gives no points either) — and the pill and status line say "No stored laser planes ·
  scan once with Marker tracking first". Before this fix the pass calibrated online from all
  pairings and saved the result, while the texts read as if a Marker pass were required first.
  Explicit plane choices (given files, online) are honoured; marker-tracked laser passes keep
  their own live calibration and message.
- Depth window: dot-tracked modes (Cross Lines + Color **and** Feature) are **not** fixed-range —
  the window limits the dots — while marker-tracked laser modes keep their fixed 150–450 mm
  (`app_scan_window.rs::fixed_range_of`).
- Distance pill: enabled by light source (Cross Lines / Single Line), so Feature gets the
  triangulated line samples like Color.
- Messages: "Waiting for the dot pattern" (Idle, dot-tracked Cross Lines), the calibrating pill
  above, "No laser line points yet · aim the lines at the object" now also for Feature; the mode
  texts (`mode_texts.rs`) carry the hint "No stickers for Feature or Color tracking (Feature needs
  a part with clear shape)" and a status that says simulator-only.

## 3. App

- The mode picker offers Cross Lines with every tracking mode (Feature included), but picking
  Cross Lines — by the light dropdown or by Shiny / metal — does **not** carry Feature tracking
  over: it chooses Marker (the established sticker workflow) and says so, where the first version
  of this branch kept Feature (review F2). Feature stays pickable on the tracking dropdown while
  on Cross Lines; Color is kept across the light change as before. Tests in `scan_modes.rs`,
  `ui_setup.rs`.
- Saved passes and capture records carry the combination as the plain `scan_config` (light +
  tracking); nothing new was added to the format, so older versions' files load as before and an
  older app simply sees an unknown combination.
- Scanner buttons: the test helper that mirrors the driver's laser capabilities now treats Feature
  like Color (next-start exposure, no auto-exposure).

## 4. Simulator tests (`crates/scancraft-pipeline/tests/cross_lines_feature.rs`)

The mock now sends the format-7-like frame for Cross Lines + Color / Feature: the dot pair in
`frame.dots` (a rectified stereo pair with its rig; the mock renders one scene through one rig, so
`dots_to_ir` stays None). The laser lines are a stand-in (two thin diagonal lines sampled from the
depth image, pose-led), as in `laser_pose_led.rs` and `turntable_table_markers.rs` — the mock
cannot draw laser lines. Run: `cargo test --release -p scancraft-pipeline --test cross_lines_feature -- --nocapture`.

Measured (release, this branch):

- **A part with shape, handheld orbit (60 frames):** Feature 60/60 tracked, 0 lost, 0 wrong,
  max error 2.80 deg / 10.4 mm against the truth. The same frames with **Color**: 2.91 deg /
  11.0 mm. Feature is within the limits Color meets on the same frames (the test asserts exactly
  that); the dot path's own envelope on this simulator is a little wider than the 2.5 deg / 8 mm
  of the on-device-depth tests in `mock_turntable.rs` — for both variants equally.
- **A round, unmarked part (smooth symmetric vase, turntable, 120 frames):** Cross Lines +
  Feature and Hybrid HD + Feature slide identically — 115 of 120 frames placed wrongly while
  claiming success in **both**, max error 119.02 vs 119.01 deg. The test asserts Cross Lines +
  Feature is not wrong-while-claiming more often than Hybrid HD + Feature; geometry alone cannot
  see the turn of a symmetric part in either mode, and neither claims success more often than the
  other.
- **Sudden loss and return (dot pair blacked out for frames 25-29):** the 5 gap frames read Lost
  and fuse nothing, the other 55 track, max error 2.78 deg / 10.3 mm, 0 wrong.
- **Stop / Continue (`note_pause`, clock +12 s):** tracking resumes on the first frame after the
  pause and stays inside the same envelope.

`examples/dots_replay.rs` now prints, for a real recording, placed and lost frames of both dot
variants (with colour / geometry only) and how far apart their poses are where both place a frame
(median and max, mm and deg), so the owner can compare the two paths on real recordings.

## 5. Open issues found (honest limits)

1. **Turntable capture on a shaped scene loses most frames.** Cross Lines + Feature with
   `TurntableContinuous` on the simulator's three-object scene tracked only 17 of 91 frames (2 deg
   per frame) and 28 of 120 (1 deg per frame), against 60/60 handheld. The round single-vase scene
   tracks 120/120 (and slides, as expected). The interaction of the turntable crop with the dot
   pose estimator needs work before turntable use; handheld is the tested path.
2. **A longer loss does not re-localise (Feature).** Measured on a 90-frame handheld orbit with
   the dot pair blacked out (ignored test `a_longer_loss_measured_for_both_variants`): a 5-frame
   gap — both variants track 85 of 90; an 11-frame gap — Feature tracks 24 and loses 66 where
   Color tracks 79 and loses 11; a 21-frame gap — both fail (24 tracked, 66 lost). The
   recovery-after-loss work **is** in the base (`scancraft-slam/src/recovery.rs`,
   `docs/reports/2026-12-24-recover-after-loss-3.md`) — an earlier wording of this note wrongly
   said it was not merged (review F4). Why the geometry-only dot path does not find its place
   again on these frames where the colour-assisted one does is not root-caused; open.
3. **Not run on the scanner.** No live Wi-Fi or USB run yet; the start sequence is verified byte
   for byte against Color's fixture, not against hardware. The scanner test plan is below.
4. Live AI mask and Check Pass are refused by design (section 2); laser planes without a stored
   set: a dot-tracked Cross Lines pass gives no line points and says to scan once with Marker
   tracking first (enforced since review F1 — before, it calibrated online from its own frames
   and saved the result).
5. **Fixed, see "Continue Pass finds its place" at the end. Continue Pass did not locate (dot-tracked
   Cross Lines, Feature and Color alike).** Through
   the app's real path (fresh pipeline, tracker rebuilt from the stored keyframes,
   `begin_locating` + `start_locating`) the continued pass places 0 of 20 frames and stays
   locating, resuming on or back over the scanned area. Root cause (measured): `DotsPose::locate_in`
   seeds the inner dot tracker with the OUTER model — the fused laser lines, 875 surfels on the
   simulator — but the inner tracker sees dense dot stereo depth, and dense frames never pass the
   location gates against the sparse line model; a pose-led frame without a fixed pose is skipped
   by design, so the outer tracker never gets one either. With a first-pass model that matches the
   inner sensor (9 039 surfels of dot depth) the same path locates and places 10-17 of 20 frames.
   The fix needs a dot-depth model in the pass's frame at Continue time (rebuilt from the pass's
   raw recording or persisted with the pass). Shared with Cross Lines + Color, predates this
   branch; no real-scanner measurement. Meanwhile nothing is fused while it cannot locate —
   pinned by `continue_pass_that_cannot_locate_fuses_nothing`. Details: "After the review" (F3).

## 6. Verification (this branch)

- `scancraft-driver-revopoint`: 213 passed, 0 failed (`-- --skip discovery`); examples compile.
- `scancraft-driver`: 71 + 1 passed. `scancraft-pipeline`: 211 passed, 0 failed, including the
  new `cross_lines_feature` tests (4/4).
- App (`-p scancraft`, full suite): 1075 passed / 2 failed under full-suite parallel load. Both
  failures are load flakes, not regressions: `round2_waiting_result_survives_every_way_out`
  passes in isolation, and `continued_pass_pictures_move_with_their_own_sessions_frames` was
  measured head-to-head against the base commit (ada6d73a, separate worktree): 6/6 passes on the
  base and 6/6 passes on this branch under identical quiet conditions, while both fail under
  full-suite load (the test has a documented load-flake history, check-pass button report round 2
  finding 9). A hunk-by-hunk review of the branch diff finds no path from these changes to that
  test (it captures Full-field HD + Feature, which the branch does not touch).
- `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: exit 0.

## 7. Scanner test plan (POP 4, firmware v5.3.99)

0. **Colour over USB, first and alone:** Cross Lines + Feature over USB with Record colour on, static scene, 20 s, Stop, and
   once more. New since the evening of 2026-12-27; the requests are those of Cross Lines + Color, which ran clean. Expect
   colour in the Camera View and a scanner that answers after Stop; if it does not, power cycle and turn Record colour off.
   Then Continue the pass on a part it has seen.
1. **Static scene, Wi-Fi:** Cross Lines + Feature, General preset, a part with clear shape (the
   shell part or a mug with a handle). Expect the same start as Cross Lines + Color (the DSP log
   shows the same messages minus the fill), frames placed by the dots, lines fused; watch the
   "Waiting for the dot pattern" pill go away and the point count grow. Then the same over USB
   (HID route).
2. **Handheld orbit around the part:** 30-60 s slow orbit. Look at tracked share, lost frames and
   the fused cloud (lines only, no dots surface); compare against a Cross Lines + Color pass of
   the same motion (Track Again can re-track the Color recording as Feature for a direct A/B).
3. **A round part (a plain cylinder or bottle), no stickers:** the mode must lose or say Slow, not
   place frames far off while claiming success — compare with Hybrid HD + Feature on the same part
   (the simulator says they behave alike).
4. **Loss and return:** cover the scanner (or switch off the dot projector by covering the lens)
   for ~2 s mid-pass, uncover; expect Lost during the cover and a re-lock after (a short cover; a
   long one may not re-lock, open issue 2).
5. **Stop / Continue and a saved pass:** Stop mid-pass, Continue **with the scanner looking at a part it
   has already scanned** (the colour stream starts about 3 s after the depth: until then it only says
   that it is looking for its place), then save, close, reopen, Continue once more, and
   replay (`--replay-pass`); the poses must match live, and Track Again must offer Feature on a
   Color recording and Color on a Feature recording only when pictures exist.

## After the review (run 4, 2026-12-27)

An independent review of `ada6d73a..54cd260a` raised four findings (F1 high, F2/F3 medium, F4 low)
and one failing app test. Each was checked in the code and measured on the simulator; what holds
is fixed on this branch, what does not is written down here.

- **F1 (high) — held, fixed.** Without stored planes a dot-tracked Cross Lines pass (Feature *and*
  Color) calibrated the laser planes online from its own frames and **saved** them to the
  per-scanner cache (`LaserPlanesChoice::Live` -> `save_to_cache`), while the pill and this report
  read as if a Marker pass were required first. Now: `LaserPlanesChoice::StoredOnly` in
  `scancraft-pipeline` and `LaserPlanes::require_stored_planes()` in `scancraft-laser` — no stored
  planes means no line points, no online calibration, nothing saved, and the session records no
  planes (origin stays Unknown, so a replay gives no points and never consults the local cache:
  `LaserPlanesChoice::NoPlanes`). The pill and the status line say "No stored laser planes · scan
  once with Marker tracking first". Explicit choices (given plane files, online calibration) are
  honoured; marker-tracked laser passes keep their live calibration. Tests:
  `scancraft-laser/tests/stored_only.rs`, `scancraft-pipeline/tests/stored_planes.rs` and the app
  text tests — each proven to fail with the fix temporarily neutered (saw FAILED, restored).
- **F2 (medium) — held, fixed.** Picking Cross Lines carried Feature tracking over (the mode table
  made it valid) where the picker used to switch to Marker. Now `reconcile_after_change` moves the
  tracking to Marker on a light or object change onto Cross Lines and says so; Feature stays
  pickable on the tracking dropdown while on Cross Lines; Color is kept as before. Test:
  `cross_lines_is_not_entered_with_carried_feature_tracking` plus the updated picker tests. The
  audit fixture `audit_start_settings.txt` still shows `FullFieldHd -> CrossLines Feature` because
  `start_settings()` sets the choice directly, not through the picker — unchanged by design.
- **F3 (medium) — the gap is real, root-caused, not fixed in this run** (fixed later the same day, see
  the last section; the two tests named here were replaced). The old test only called
  `note_pause` on the same pipeline; the app's Continue Pass builds a fresh pipeline and calls
  `begin_locating` + `start_locating`. Through that real path the continued pass places 0 of 20
  frames (Feature and Color, resuming on at frame 41 or back over the scanned area at frame 8) and
  stays locating. Root cause, measured: `DotsPose::locate_in` seeds the inner dot tracker with the
  outer model — the fused laser lines, 875 surfels here — but the inner tracker sees dense dot
  stereo depth, and dense frames never pass the location gates against the sparse line model; a
  pose-led frame without a fixed pose is skipped by design (`scancraft_slam::Tracker::register`),
  so the outer tracker never locates on the lines either. With a first-pass model matching the
  inner sensor (9 039 surfels of dot depth) the same path locates and places 10-17 of 20 frames
  (ignored test `continue_pass_locates_when_the_model_matches_the_dot_sensor`). The fix needs a
  dot-depth model in the pass's frame at Continue time — rebuilt from the pass's raw recording or
  persisted with the pass; the path is shared with Cross Lines + Color and predates this branch,
  and no real-scanner measurement exists. What is pinned now: while the pass cannot locate, no
  frame is placed, stored or fused (`continue_pass_that_cannot_locate_fuses_nothing`), so a
  Continue Pass that never finds its place damages nothing.
- **F4 (low) — the behaviour holds, the report's reason was wrong, corrected.** The 11-frame
  numbers reproduce exactly (Feature 24 tracked / 66 lost, Color 79 / 11, on a 90-frame orbit;
  ignored test `a_longer_loss_measured_for_both_variants`). The recovery-after-loss work **is** in
  the base (`scancraft-slam/src/recovery.rs`, `docs/reports/2026-12-24-recover-after-loss-3.md`);
  section 5 item 2 now says so and marks the Feature-vs-Color return difference as not
  root-caused. Fixing the tracking behaviour itself is algorithm work, not a review fix.
- **The failing app tests** (`continued_pass_pictures_move_with_their_own_sessions_frames`, and
  in this run also `round2_discard_result_closes_the_tab`): pre-existing load flakes with no path
  from this diff. Both pass in isolation on this branch (re-run after the suite, before and after
  the revert below); the previous run measured the first 6/6 quiet on base and branch and failing
  under full-suite load on both. A helper change that made the pump wait for the second session's
  stored frames was tried and **reverted**: under load it lengthens the second session (rows
  accumulate while tracking is lost), which moved the failure from the keyframe-count assert to
  the repair-quality assert instead of fixing it. The real fix is making these tests' data
  independent of wall-clock load (the simulator drops frames when the worker cannot keep up) —
  open, not attempted here. `round2_discard_result_closes_the_tab` captures Full-field HD +
  Feature and touches no code this diff changes; in the second suite run (exact pushed tree) it
  passed while the first flake failed at its original assert — the failure set moves with load,
  not with this diff.

Not re-verified here (reviewer's own notes, not counted as findings): one old fixture section
(USB · Hybrid HD · Color · colour off) changed order despite the "unchanged" claim; the turntable
numbers on the shaped scene; the round-part test only shows Feature is no worse than Hybrid HD +
Feature.

Verification of the fixes (this run):

- `cargo test --release -j4 -p scancraft-laser -p scancraft-pipeline -p scancraft-driver -p scancraft-driver-revopoint -- --skip discovery`: exit 0, every suite ok — including the new
  `stored_only.rs` (1), `stored_planes.rs` (1) and `cross_lines_feature` (5 passed, 2 ignored
  measurements, both also run green with `--ignored`).
- App suite `cargo test --release -j4 --no-fail-fast -p scancraft -- --skip discovery`, run twice:
  first 1076 passed / 2 failed (both load flakes named above; the helper change was still in that
  tree), then on the exact pushed tree 1077 passed / 1 failed — only
  `continued_pass_pictures_move_with_their_own_sessions_frames`, at its original assert (line 288,
  "the second session stored frames: 1"), while `round2_discard_result_closes_the_tab` passed,
  so the failure set moves with load, not with this diff. Both flakes green in isolation (re-run
  three times across the runs); every test in the modules this diff touches (scan_modes, ui_setup,
  audit_texts, ui_viewport, ui_shell, replay) passed in both runs.
- `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: exit 0 (re-checked
  scancraft-laser, scancraft-pipeline and the app with these changes).

CROSS FEATURE DONE: works on the simulator (handheld tracking within the Color variant's own limits, round part no worse than Hybrid HD + Feature, loss/return and Stop/Continue pass); review F1/F2 fixed (stored-planes rule, picker keeps Marker), F3 root-caused and pinned (Continue Pass cannot locate in the line model, fuses nothing), F4 corrected; not yet run on the scanner, turntable capture, long-loss re-localisation and Continue Pass locating open

## Continue Pass finds its place (2026-12-27, evening)

Branch `agent/combined-1227`. Tracking Color or Feature on the dot pattern, handheld.

**The dot model alone is not enough.** The first idea was to keep the dot tracker's own model (points,
normals, stored views) and to locate in it by shape. Tried first on a recorded desk scan (957 pictures,
stopped after 478): it locates at some cuts, and at others (after 150, 300, 350 pictures) not once in 100
pictures although the scanner stood right on it. No threshold separated its right places from doubtful
ones: a desk fits along itself.

**The place comes from the colour pictures, the shape checks it.** While a capture runs, the dot tracker's
frames that show something new (10 mm or 5 degrees apart) keep their colour picture's corners: pixel, surface
point, 256-bit descriptor. They stay with the pass (`scancraft_slam::PlaceFrame`,
`scancraft-slam/src/place.rs`). A continued capture matches its picture against each kept one, solves the
pose (RANSAC + PnP, at least 20 agreeing points, spread over the picture, no rival place), and lets the
dot surface refine it. The surface may move it by 5 mm / 3 degrees at most, and two pictures must agree before anything
is fused. Corners that stand still in the picture are left out: that is the scanner's own projected light.
The search by shape is off for these passes, so a place the pictures do not show is never taken. Both
trackings use the same path: Feature needs the colour pictures for it too, so Record colour must be on.

**What is kept, and when it is dropped.** `pass-<id>/places.bin` (optional; about 22 MB for the 34 s before the cut). It holds the
frames of all captures of the pass. Its key is the ids and poses of the stored frames: when these are not
the ones it was written for, the file is not used. Track Again makes new ones; scaling drops them (Check Pass
does not run on laser passes); those of discarded frames stay but are not used, and Undo brings them back. Save As,
bundles, tabs and Add Passes carry them. A file that cannot be read is named when the project opens and kept by a save.
A pass without any (from before, without colour pictures, scaled) is refused before the capture starts, with the reason
(texts: "After its review" below).
The capture record names the rule per session (`dot_place`); a session without it replays as it ran.

**The recording, cut in two and replayed with `--replay-pass`** (session 1 against the uncut run, poses compared
400 mm in front of the scanner). It is a USB recording of Cross Lines + **Color**; the Feature rows are the same recording
with its tracking set to Feature, so its colour pictures were there. A real USB Feature pass had none before the
change under "After its review":

| Tracking, session 1 goes on at | before | locating | placed (uncut run) | median | worst |
| --- | --- | --- | --- | --- | --- |
| Feature, the picture after the stop | 0 of 479 | 2 pictures | 47 (47) | 0.86 mm / 0.7 deg | 1.79 mm / 1.2 deg |
| Feature, picture 310 | - | 2 | 214 (216) | 0.10 mm / 0.1 deg | 1.37 mm / 1.7 deg |
| Feature, picture 190 | - | 2 | 334 (336) | 0.08 mm / 0.1 deg | 0.95 mm / 1.5 deg |
| Color, the picture after the stop | 0 of 479 | 2 | 25 (6) | 4.9 mm / 0.5 deg (4 pictures) | 5.2 mm |
| Color, picture 190 | - | 2 | 99 (214) | 0.48 mm / 0.3 deg | 13.2 mm / 7.9 deg |

- Three captures (Feature: pictures 1-300, 281-478, 421-957; the third starts where only the second has been): the
  second finds its place with the 2nd picture, the third with the 3rd; 196 of 198 and 102 of 105 placed, median 0.07 and
  0.20 mm, worst 0.55 and 2.38 mm.
- About 47 pictures after the stop the scanner reaches a part it has never seen; the uncut run is lost there
  too. The remaining 432 pictures place nothing in either run.
- Clouds: the share of points with another one more than 1.5 mm off along the normal is 52.8 % against 53.5 % uncut
  (Feature), 67.6 % against 67.8 % (Color): no second surface.
- The first cut of this recording took the colour file apart by its share, not by its time: session 1 had no colour for its
  first 24 pictures and then found nothing before the unseen part. Cut at the same moment in both files it is
  the table above; the build before the change still places none of the 479 there. A capture whose pictures show
  nothing known stays locating and adds nothing.
- Records from before (`dot_place` absent) replay bit for bit as they did: 957 rows, same cloud.
- Color's large differences are Color's own: its uncut run is up to 36 mm off the Feature run before the cut,
  misled by the projected light in the pictures (below).

**Cost.** Same poses and points with and without the rule, 68.6 against 68.1 ms per picture. At the stop
22 ms for 106 frames. Locating takes 75-130 ms per picture.

**A crash on the way.** A replay of the look-back ended in a panic of the k-d tree (kiddo) in the tracker's model:
points that share a coordinate by chance, in about one of a thousand models of 140 000 points. Any long capture could
have met it. Such a model is now built again with another jitter; all others are built as before
(`a_model_with_points_tied_by_chance_still_gets_its_index`).

Open:

- Not tried live. The colour stream starts about 3 s after the depth: a continued pass cannot find its place before that.
- Some places need many pictures or are not found (few corners: a plain surface close up). Library runs on the same
  recording: most cuts at the 2nd picture, one after 11, one after 51, one not within 120.
- Color takes the scanner's projected light for features of the scene.
- **Color after a loss.** The colour tracker of a continued capture starts without the colour pictures of the captures before.
  Finding the place does not need them, coming back after a loss does: going on at picture 190 the capture is lost after 99
  pictures and stays lost, where the uncut run is lost after 153 and comes back three times (61 pictures more). The kept
  pictures are used only until the place is found; using them after a loss too would be the next step.
- The simulator draws no laser lines, so no automatic test replays a continued pass of this kind through the app; the
  pipeline tests use stand-in lines, the replay was checked on the recording.
- Turntable passes in this mode cannot be continued ("After its review"). The desk in their pictures stands still while
  the object turns, so the pictures cannot place them.
- **A print that repeats.** Two labels of the same kind, wallpaper, a woven mat: when the pass has seen both copies, a
  picture that fits both places nothing. When it has seen only one and the scanner looks at the other, the place found is
  off by the distance between them (review probe: a flat print repeating every 450 mm, one copy scanned: 41 mm found
  where 490 mm was right). The surface check does not notice it when the shape repeats too, as on a flat desk. No
  relocaliser that works on pictures can tell the two apart; continue on a part of the scene that exists only once.

Tests: `scancraft-pipeline/tests/cross_lines_feature.rs` (`continue_pass_finds_its_place_in_what_every_capture_saw`: two
stops, going on and looking back, Color and Feature; `continue_pass_that_cannot_locate_fuses_nothing`: another scene,
no kept frames, the old rule, no colour pictures), unit tests in `place.rs` / `places.rs`, `places_round_trip_and_a_damaged_file_is_refused`,
and in the app `a_dot_pass_is_continued_only_with_what_its_place_is_found_on`, `place_frames_are_saved_and_dropped_when_the_poses_are_not_theirs`,
`place_frames_move_with_the_frames_they_belong_to`, `a_dot_pass_keeps_its_place_frames_when_the_capture_ends`.
App suite: 1109 passed, 2 failed (`laser_rows_show_in_laser_modes_only`,
`the_laser_rows_fit_beside_the_image_at_the_small_window_sizes`); both fail the same way in the build of this branch
before the change.

### After its review (2026-12-27, night)

Eight findings, two of them the same.

- **Colour over USB (high).** Cross Lines + Feature sent no colour over USB, so such a pass could never be continued, and the
  refusal told the user to start a new pass, which then was refused the same way. Now the mode records colour over USB when
  Record colour is on (the default). The scanner gets exactly the requests of Cross Lines + Color over USB, which ran live
  without trouble (`docs/protocol/captures/2026-12-04-usb-modes.md` section 7): in
  `tests/fixtures/request_sequences.txt` the Feature sections with colour are the recorded Color ones. The marker modes stay
  without colour over USB. **Not run on the scanner yet: first item of the test plan in section 7.**
  - The refusal names the reason: "Pass 1 was scanned without colour pictures, by which the scanner finds its place again: start
    a new pass with Record colour on." On a scanner or link without colour: "The scanner finds its place again in Pass 1 by
    colour pictures, but this scanner has no colour camera: start a new pass instead."
  - Scan Setup and the dock say it before the capture: "Without colour, Continue Pass will not work for this pass: ...".
  - A Feature pass that Track Again made from a Color one is continued with colour, whatever its setting says.
- **Turntable passes (low).** Measured on the simulator: two scenes, two prints, 1 and 3 degrees a picture, going on and
  looking back, both trackings: not one picture placed in 32 runs. Continue Pass is refused now ("The scanner cannot find its
  place again in Pass 1, a turntable pass with Cross Lines and Color tracking: start a new pass instead."). The capture
  itself is unchanged (`a_continued_turntable_pass_finds_no_place`).
- **An unreadable `places.bin` (medium)** was deleted by the next save. It is now treated like the other files of a pass
  (`unread.rs`, `Part::Places`): named when the project opens, kept by a save, taken along by Save As; Continue Pass asks to open the
  project again. A readable file with another key is still dropped: it belongs to other poses.
- **Discard, Continue, Undo (low).** The frames of the discarded stretch were lost for finding the place. They now stay with the
  pass, are not used while the stretch is discarded, and count again after Undo
  (`a_discarded_stretch_that_comes_back_gives_places_again`). They are saved too, because a stretch can come back after opening.
- **A repeating print (medium)**: a limit of the method, now stated under "Open" above. Not changed.
- **Refuted.** "Track Again of a pass without pictures lets the laser lines locate": laser depth is pose-led, so without a dot
  pose every picture is skipped as lost (`run_with`); `continue_pass_that_cannot_locate_fuses_nothing` runs this case, 0 placed.
  "Check Pass drops the places without saying so": Check Pass refuses Cross Lines and Single Line passes (`check_pass_refusal`);
  the line named belongs to a development aid. The sentence above that said otherwise is corrected.

**Checks.** The tests of the five changes (colour over USB, turntable refusal, setup note, unreadable file, discarded stretch)
were seen failing with the change switched off; the wording of the refusals and the colour of a continued Feature pass are
asserted, but were not tried that way. Six replays of the desk recording
(Feature going on after the stop and at picture 190, Color, the first cut, three captures, a record from before) give the same
poses and clouds, bit for bit, as the build before these fixes. Tests: pipeline 218, tracker 225, driver (POP 4) 220, colour, files and
driver interface 234 passed; app 1110 passed, 2 failed (the same two as above). The texts were not looked at in a window.
