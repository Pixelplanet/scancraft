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
  for them (on by default, without the fill); over USB this mode sends no colour at all (the
  colour-off rule keys on tracking != Color; for Feature the pictures are not needed and the
  lines + dots stream next to RGB over USB is unverified). Stop is the same close sequence as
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
- Continue Pass: **refused for dot-tracked Cross Lines** (both Feature and Color; second review
  F3, fixed): the continued pass cannot find its place in the sparse line model (root cause:
  open issue 5), so the app now greys the Continue button with the reason "Cross Lines placed by
  the dots cannot find its place again yet: start a new pass and align it" instead of starting a
  capture that would stay "Locating" and fuse nothing. A new pass with the same settings stays
  allowed (it locates nothing). The same-pipeline pause works and is tested in section 4.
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
- **Pause (`note_pause`, clock +12 s, the same pipeline):** tracking resumes on the first frame
  after the pause and stays inside the same envelope. This is the same-pipeline pause only: the
  app's Continue Pass (a new capture session on the pass) is refused for dot-tracked Cross Lines
  (section 2) — it never located.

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
5. **Continue Pass cannot locate (dot-tracked Cross Lines, Feature and Color alike) — now
   refused in the app (second review F3).** Through the app's real path (fresh pipeline, tracker
   rebuilt from the stored keyframes, `begin_locating` + `start_locating`) the continued pass
   placed 0 of 20 frames and stayed locating, resuming on or back over the scanned area. Root
   cause (measured): `DotsPose::locate_in` seeds the inner dot tracker with the OUTER model — the
   fused laser lines, 875 surfels on the simulator — but the inner tracker sees dense dot stereo
   depth, and dense frames never pass the location gates against the sparse line model; a pose-led
   frame without a fixed pose is skipped by design, so the outer tracker never gets one either.
   With a first-pass model that matches the inner sensor (9 039 surfels of dot depth) the same
   path locates and places 10-17 of 20 frames. The fix needs a dot-depth model in the pass's frame
   at Continue time (rebuilt from the pass's raw recording or persisted with the pass). Shared
   with Cross Lines + Color, predates this branch; no real-scanner measurement. Until then the
   app refuses the continue with the reason (section 2); what is pinned in the pipeline:
   while the pass cannot locate, no frame is placed, stored or fused
   (`continue_pass_that_cannot_locate_fuses_nothing`), so a Continue Pass that never finds its
   place damages nothing. Details: "After the review" (F3) and "After the second review".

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
5. **Stop / Continue and a saved pass:** Stop mid-pass, Continue, then save, close, reopen and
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
  `cross_lines_is_not_entered_with_carried_feature_tracking` plus the updated picker tests —
  proven to fail without the fix: with both gates neutered, exactly the three F2 tests fail
  (`cross_lines_is_not_entered_with_carried_feature_tracking`, `picking_shiny_...`,
  `shiny_is_offered_with_the_laser_lines_only`), 9 others pass; restored, 12/12 green. The
  audit fixture `audit_start_settings.txt` still shows `FullFieldHd -> CrossLines Feature` because
  `start_settings()` sets the choice directly, not through the picker — unchanged by design.
- **F3 (medium) — the gap is real, root-caused, not fixed in this run.** The old test only called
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

## After the second review (run 6, 2026-12-27)

A second independent review of `54cd260a..1a541221` raised three findings. Each was checked in the
code; the two that hold are fixed on this branch (`2e1f5d85`), each with a test seen failing with
its fix neutered and passing restored.

- **F3 (medium) — held, fixed.** Continue Pass was offered for a dot-tracked Cross Lines pass it
  cannot continue: `locate_blocked_with` returned None for Feature and Color, so the button stayed
  enabled and the capture would stay "Locating" forever, fusing nothing. Now a continue whose
  settings are Cross Lines + Feature/Color is refused with the reason "Cross Lines placed by the
  dots cannot find its place again yet: start a new pass and align it"; a new pass with the same
  settings stays allowed (a fresh scan does not locate), Marker tracking on the same light is still
  judged by its marker count, and surface modes are unaffected. Test
  `continue_is_refused_for_dot_tracked_cross_lines` (app): with the rule neutered it fails at its
  first expect (no refusal); restored, it passes. The root cause (open issue 5) and the fix
  direction (a dot-depth model kept with the pass) are unchanged.
- **New low (from the F1 fix) — held, fixed.** The capture files are written at the start, before
  the laser planes are known, and next only after 30 s (`CAPTURE_FILES_EVERY`); `set_laser_planes`
  updated only the in-memory record, so a crash in that window left the record on disk naming no
  planes and `laser_choice` picked `NoPlanes` for a dot-tracked session although the live run had
  fused lines from stored planes. Now the worker flags the update that logs the planes
  (`ScanUpdate::capture_files_dirty`, carried over a full UI queue like the neighbouring fields)
  and the app writes the capture files at once. Test
  `capture_files_are_written_again_as_soon_as_the_laser_planes_are_known` (app, Cross Lines +
  Marker on the simulator — its planes are known from the first frame whatever the machine's cache
  holds, so the test needs no environment): with the handler neutered it times out after 15 s
  waiting for the planes on disk (well under the 30 s tick); restored, it passes.
- **F4 (low) — unchanged, re-measured, documented open.** No tracking code changed. The ignored
  measurement test `a_longer_loss_measured_for_both_variants` re-run on this head reproduces the
  report's numbers exactly: a 5-frame gap — both variants 85 tracked / 5 lost; an 11-frame gap —
  Feature 24 tracked / 66 lost where Color 79 / 11; a 21-frame gap — both 24 / 66. The
  Feature-vs-Color return difference stays not root-caused (open issue 2); fixing it is algorithm
  work, not a review fix.
- **Known consequence of the F1 rule** (the second reviewer's note, explicitly not counted as a
  finding): Track Again on a recording made without planes gives no line points even after a later
  Marker pass has calibrated them — the replay uses the session's own recorded planes, never the
  later cache. Intended under the stored-planes rule; recorded here so it is not re-reported.
- **The report's wording corrected** (in `2e1f5d85`): section 4's Stop/Continue bullet now says
  plainly that only the same-pipeline pause is meant, section 2 and open issue 5 say the continue
  is refused, and the last line no longer lists Stop/Continue among what works.
- **The app tests that fail under full-suite load, re-checked on this head.** Full suite on
  `2e1f5d85` (`cargo test --release -j4 --no-fail-fast -p scancraft-driver -p
  scancraft-driver-revopoint -p scancraft-pipeline -p scancraft-laser -p scancraft -- --skip
  discovery`): every target ok except the app bin suite — 1077 passed / 3 failed / 41 ignored
  (779.6 s): `continued_pass_pictures_move_with_their_own_sessions_frames`
  (check_pass_fix_tests.rs:288), `round2_card_sentences_use_the_apps_own_numbers` (:1350) and
  `results_do_not_outlive_a_change_of_their_passes_frames` (audit_tests.rs:1155). All three pass
  in isolation on this head (`--test-threads=1`: 3 passed in 29 s), and the two run-5 flakes
  (`round2_card_goes_with_its_pass`, `reject_and_cancel_leave_the_pass_bit_for_bit`) passed inside
  this full-suite run. `continued_pass_pictures` was proven pre-existing by a head-to-head: the
  base commit `1a541221` fails the same assert family under the same 5-test/3-thread command on
  this machine (27.46 mm / 6.0000043 deg) where the branch passes 3/3 alone (27.20 mm / 6.000005
  deg under load). The other two have no path from this diff: all three captures are Full-field
  HD, the F3 refusal fires only for Cross Lines, and `capture_files_dirty` is set only when laser
  planes are logged, which never happens in these captures. The failure set moves with load, not
  with the diff (documented since run 4; run 5 measured two different failure sets on one tree). A
  second full app-suite run on the same tree `2e1f5d85` gave 1077 passed / 3 failed again with a
  different set (`checked_pass_survives_save_reopen_bundle_continue_and_track_again` in place of
  `round2_card_sentences_use_the_apps_own_numbers`); all four distinct names across the two runs
  pass in isolation (4 passed in 41 s, `--test-threads=1`).

Verification of the fixes (this run):

- New app tests: 2 passed with the fixes; both seen FAILED with their fix neutered (`if false &&`
  on the rule / on the handler), restored and re-run green.
- F4 measurement: `cargo test --release -p scancraft-pipeline --test cross_lines_feature --
  --ignored`: 2 passed (81 s), numbers above.
- Full suites on the pushed tree `2e1f5d85`: see the bullet above — 36 `test result: ok` targets
  (driver 71, driver-revopoint 213, the pipeline, laser, e2e and other suites), app bin 1077
  passed / 3 failed in each of two runs (different failure sets, all green in isolation, one
  proven to fail on the base too).
- Windows cross check `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: exit 0;
  the `test-bin-scancraft` unit (all 81 app sources, including the four files this fix touches and
  the cfg(test) modules with the new tests) was recompiled for the target in this run.

CROSS FEATURE DONE: works on the simulator (handheld tracking within the Color variant's own limits, round part no worse than Hybrid HD + Feature, a 5-frame loss recovers in both variants, the same-pipeline pause works; Continue Pass now refused for dot-tracked Cross Lines with the reason), second-review F3 and the crash-window capture write fixed on top of the first review's F1/F2, F4 re-measured and documented open, app-suite load flakes pre-existing (proven on base); not yet run on the scanner, turntable capture, 11-frame-loss re-localisation for Feature and Continue Pass locating open, 2e1f5d85
