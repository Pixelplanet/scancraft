# POP 4 over USB: the missing and weaker modes (2026-12-11)

Branch `agent/usb-modes2` on `agent/integ-1211` (`ae6d200`). Offline only: the scanner was in use
by the user's ScanCraft over USB, so nothing here contacted it. Sources: the docs named below, the
user's recordings of 2026-12-04 to 2026-12-11 (outside the repository), and Revo Scan's own
`sdk.log` of its USB sessions (read only, serial replaced by `<SERIAL>`; findings in
`docs/protocol/captures/2026-12-07-usb-hid-commands.md` §9).

The user's report that started it: Full-field HD over USB "barely recording any points", perhaps
too bright with the lights on and too dim with them off, at 13 fps.

## 1. Answer to the user's report

- **13 fps is the scanner's own Full-field rate over USB.** Revo gets 11.0-12.5 fps in the same
  mode over USB (sdk.log 2026-12-08 18:36:50-18:37:20); our passes run at 12.4-12.6 fps by the
  device counter. Half of those frames repeat the previous IR images (372 of 745 on the evening
  pass; also on Wi-Fi), so about 6 fps carry new images.
- **The room light matters, in both directions, as the user suspected.** Per-frame IR statistics
  and depth coverage of the user's passes (`examples/ff_exposure_replay.rs`, preset 3000 µs /
  gain 1 in both):

  | Pass (Full-field + Marker, USB) | IR mean (median) | Saturated | Depth coverage median | Coverage vs IR mean |
  | --- | --- | --- | --- | --- |
  | 2026-12-11 morning (`ff-vs-laser/fullfield`, 65 s) | 18 | 0.2 % | 7.2 % | **+0.62**: darker frames lose depth |
  | 2026-12-11 evening, the "few points" pass (`ff-few-points`, 57 s) | 26 (19-45) | 0.2 % | 5.1 % | **-0.68**: brighter frames lose depth (IR mean < 20: 14.1 %, 20-40: 4.2 %) |

  Saturation stays below 0.5 % of the pixels, so it is not clipping: room light raises the IR
  level and washes out the projected pattern. A fixed exposure cannot suit both rooms; the
  exposure has to follow the depth it gives, not the brightness.
- **Most of the point loss in the evening pass is host-side, not exposure.** A parallel analysis
  (`scancraft-eval/eval/2026-12-11-ff-few-points/analysis/area.txt`, not part of this work)
  replays the same recording with the old fusion rules at 921 540 points against 112 701 with
  the new defaults. Exposure explains the lower coverage (5.1 % against 7.2 %), not that factor.
- **What changes now:** live exposure over HID (behind a switch until checked live, §3 item 1;
  plain Full-field with Feature / Color tracking only, so not yet in the user's Full-field +
  Marker passes, and only within Revo's live 3000-5100 µs), a
  draft auto exposure that steers by depth coverage (not wired), and the advice to try the Dark
  preset in a dim room with Feature / Color tracking (over Wi-Fi it gave twice the points per
  frame on a dim scene at 12.2-12.5 fps; Revo has no Dark preset with Marker tracking).

## 2. Every combination USB lacks or runs worse

Revo's POP 4 table is light source x tracking x object (`docs/protocol/modes.md`); the USB state
is `modes::pop4_modes_usb_for(true)` and `docs/architecture/scan-modes.md` "Over USB".

| # | Combination | Wi-Fi / Revo | USB before this work | Cause | Done now (offline) | State after |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | Full-field + Feature / Color / Marker, General | Wi-Fi: sliders live; Revo USB: exposure writes into the running stream, 11-12.5 fps | sliders only at the next start, preset holds the pass; 12.5 fps | our USB rule (no traffic during a stream) from the selector-7 wedges; Revo does it over HID | live exposure writes over HID behind `SCANCRAFT_USB_LIVE_EXPOSURE=1` (plain Full-field only, 3000-5100 µs, no gain; Marker passes keep next start); app coalesces slider changes; exposure analysis of the user's passes; draft coverage-steered auto exposure; `mode_check` `MODE_CHECK_EXPOSURE_AT`; Revo log in HID §9.1 | switch off by default; live step 1; Marker needs Revo's own Marker-mode writes first |
| 2 | Full-field + Global Marker, General (map capture, track against map) | Wi-Fi: phase 1 only, two-step workflow not exercised | offered, never run | nobody ran it; driver side = Full-field + Marker | replay test runs both steps on the morning USB pass: map 83 markers (refine 0.169 -> 0.095 mm), step 2 tracks 403 of 806 frames as Marker does (the rest are repeated-IR frames), median 0.12 mm, max 4.6 mm / 1.1° from the Marker poses | live step 3 |
| 3 | Full-field + Feature / Color, Dark and Face | Wi-Fi: Dark 12.2-12.5 fps, 2x points on a dim scene | offered, not measured | no measurement | test pins the exact setup per preset on both links (Dark `0x911 5400`, `0x903 0x40`, `0xa04 1`; Face `4600`, `0x20`, `0xa04 0`), each fits one HID block; doc advice | live step 2 |
| 4 | Hybrid + Feature / Color, General | Revo USB 21.2 fps | 10.6 fps processed | **not the device**: the 2026-12-04 USB recording has 47 ms device steps (~21 fps, HID §9.2); 93 ms per frame is host stereo + tracking | Revo's USB start sequence behind `SCANCRAFT_USB_HYBRID_REVO=1` (no `0x903` for General, `0xb11 11000`, Revo's order and repeats); native media type chosen by highest nominal rate and logged (was the first match, which the device lists at 15 fps first, so no change expected); `examples/frame_intervals.rs` | host speed is the open point; live step 4 |
| 5 | Hybrid + Feature / Color, Dark and Face | Wi-Fi measured | offered, not measured | no measurement | test: every preset's exposure (max 5400 µs) fits the 7000 µs frame time | live step 4 |
| 6 | VCSEL + Feature / Color, all presets | Wi-Fi 15-18 fps; Revo USB 19-21.5 fps | not offered (~1.9 fps on Y16 640x1024 slots) | wrong UVC format: Revo opens `PAIR` 640x512 = YUY2 640x512 (HID §9.3) | YUY2 640x512 decoder with a stereo / one-camera-twice / dark check (`usb::frames::classify_pair`), behind `SCANCRAFT_USB_VCSEL_PAIR=1`; frames that are no stereo pair are dropped. Only the UVC format is Revo's: our start still sends the slot geometry by CGI (640 x 1024 rows), Revo sends no display / format CGI over USB at all (HID §9.3) | still off over USB; live step 5, strictly last |
| 7 | Cross Lines / Single Line + Marker / Global Marker, General: rate and second start | Revo USB 104.5 fps for many scans in one session | 33 000 µs default (~30 fps); 7000 hangs on the second start | Revo never closes the stream between scans: pause `0x483`, `0xb04 0`; resume = setup again + `0x701 1` (HID §9.4); we close and reopen with display / format CGI every time | pure plan `streams/laser.rs::usb_restart` + `USB_PAUSE` / `usb_resume` with tests (not wired: the device binds consumer and recorder to the stream task); laser setup diff to Revo recorded (`0x903 0x10`, fill 120 vs 38, Revo's repeats) | wiring is the next code step; live only after it |
| 8 | Laser modes, Dark / Reflective / Outdoor | Wi-Fi: laser auto exposure | preset exposure only; Dark never run (dark table: calibration stuck with General) | fixed exposure (Revo over USB keeps `0xb08` fixed too) | nothing offline moves it (values are baked into recordings) | live step 6 |
| 9 | Cross Lines + Color, all presets | Wi-Fi 10 000 µs (~20 fps) | 33 000 µs, ~14 fps, moving scene untested | cautious default after a selector-7 wedge | colour pairing already logged and replayed (c78d8f8); nothing else offline | live step 7 |
| 10 | Laser + Marker with colour texture | Wi-Fi has it | off over USB | turned off after wedge event 7 | none: Revo's USB laser marker scans open no RGB stream either (HID §9.4) | matches Revo; no step |
| 11 | Feature / Color tracking with a moving scanner (Full-field Color, Hybrid, Cross + Color) | Wi-Fi handheld (older firmware) | only turntable runs | not tested | none possible offline | live step 8 |
| 12 | Auto Turntable (all objects) | Revo has it | missing on every link | turntable BLE protocol not analysed | none (not a USB issue) | needs a BLE capture with Revo |

## 3. What was done, per item

1. **Full-field live exposure (item 1).**
   - `ControlTransport::preisp_during_stream` (default = `safe_during_stream`);
     `control::full_field_camera_write` accepts exactly `0x488 0|1`, `0x911 <us>` with
     3000 <= us <= 5100 (`control::USB_LIVE_EXPOSURE_US`, the values Revo sent live, inside the
     7000 µs frame time) and `0xb07 0`. `UsbControl::with_live_camera` lets those through only
     when the commands go as HID reports. Tests check that the gain `0x903`, exposures outside
     3000-5100 µs, `0xb08`, `0x910`, `0xb04`, `0x483`, `0x701`, other fill LED values, malformed
     or chained text, the switch off and selector 7 are all refused.
   - `device.rs`: with `SCANCRAFT_USB_LIVE_EXPOSURE=1` and HID, a plain Full-field stream
     (preview, Feature or Color tracking) takes the Exposure slider at once as Revo sends it
     (`0x488 1`, `0x911`, `0xb07 0`), clamped to 3000-5100 µs; the user's value is kept for the
     next start. The gain is not sent live over USB (Revo's USB log has no `0x903` during a
     stream; it waits for the next start). Full-field + Marker / Global Marker takes nothing live:
     its setup lights the markers with `0xb07 34` / `0xb13 1` / `0xb01 1`
     (`streams/marker.rs`), Revo's `0xb07 0` would switch that light off mid-pass, and what Revo
     sends live in Marker mode is not recorded; the values wait for the next start. Laser, Hybrid
     and VCSEL streams are unchanged (tests). Known gap: the capability is per light source, so
     the camera view says `Live` for Full-field also for the gain and in Marker passes.
   - App (`apps/scancraft/src/param_sender.rs`): runtime parameter changes go through one send
     task, in order; per kind only the newest unsent value waits and a kind goes out at most once
     per 300 ms. A one-second slider drag now sends about four exposure writes (was about 60, one
     task each, racing for the device lock), the newest value last (test).
   - `streams/ff_exposure.rs`: IR statistics, depth coverage and a draft auto exposure. It probes
     one 1.3x step, compares the mean coverage of 6 settled frames, keeps the better direction,
     holds 60 frames when neither step helps, steps down on > 2 % saturated pixels, and stays
     within 1500-8000 µs (above about 8 ms the USB rate halves). It is not wired into a stream.
   - `examples/ff_exposure_replay.rs` (the table in §1) and `mode_check`
     `MODE_CHECK_EXPOSURE_AT=20:5000,40:3000` for the live step.
2. **Global Marker (item 2).** `ReplayTuning::pipeline_made` hook, and the ignored test
   `replay::tests::global_marker_steps_replay_on_a_usb_full_field_marker_pass`
   (`SCANCRAFT_FF_MARKER_PASS`). It builds scratch projects that only reference the recording:
   Marker, Global Marker without a map (Build), the map capture (CaptureMap, map refined and
   stored as the app does), and Track against that stored map. Results are in the table. In
   the replay the capture session also fuses a surface; live the app calls `markers_only`.
3. **Full-field Dark / Face (item 3).** Setup test per preset on both links. The doc advice is in
   scan-modes.md.
4. **Hybrid (items 4, 5).**
   - `hybrid::usb_sequence`: Revo's USB start, used only with `SCANCRAFT_USB_HYBRID_REVO=1`.
     Both links default to `hybrid::wifi_sequence`, the old sequence. Both are pinned by a test.
   - `usb::frames::pick_native_type`: the fastest native type of the wanted subtype and size,
     logged as `USB depth camera: … nominal … fps`.
   - `examples/frame_intervals.rs`: the device counter steps of any recording.
5. **VCSEL (item 6).**
   - `uvc_format_for(spec, vcsel_pair)` and the switch `SCANCRAFT_USB_VCSEL_PAIR=1`. Only the UVC
     format follows Revo: `start_stream` still sends `set_stream_format(1, 2, 640, 1024)`, the
     four-slot geometry (frames of 1,310,720 bytes), while the PAIR frame is 655,360 bytes.
     Revo's sdk.log shows no display / format CGI in any of its USB starts (HID §9.3), so there is
     no Revo value to copy; which of "slot geometry", "512 rows" or "no CGI" the device needs is
     open, and the switch keeps the slot geometry until step 5 shows it.
   - `decode_uvc` picks the pair decoder by buffer size.
   - `classify_pair`: normalised cross-correlation over horizontal shifts up to 256 px (the same
     viewpoint matches best at no shift), then the same rows against ±1-6 rows to tell rectified
     from raw. It is tested on synthetic speckle.
   - The VCSEL stream drops frames without a right image.
   - VCSEL stays `NotImplemented` over USB.
6. **Laser restart (item 7).**
   - `USB_PAUSE`, `usb_resume(setup)` and `usb_restart(..)` with tests. KeepOpen only applies
     over USB, with `SCANCRAFT_USB_LASER_KEEP_OPEN=1`, for the same plain laser stream and
     spec. Wi-Fi, a format change, Cross <-> Single and the lines + dots stream all get Full.
   - The resume test runs the real `LaserLines::configure`: the setup again, then `0x701 1`,
     with no `close_stream_all` and no display / format CGI.
   - Not wired into `device.rs`. Stop must keep the reader task alive and the next start must
     hand it a new frame consumer and recorder. Today both are bound when the stream opens
     (`start_stream` -> `media.open_depth`).

Default behaviour is unchanged for users: every new path is behind an off-by-default switch, and
`modes::pop4_modes_usb_for` offers the same combinations as before.

## 4. Live plan for the next scanner session

Follow `docs/HANDOFF.md` §3:
- One client: close Revo Scan, and the app too when running `mode_check`.
- End every stream through Stop or by letting the tool finish. Never kill a streaming process.
- After any failed start, run no further risky step.

Health check after each step:

`mode_check usb fullfield feature general 40`

It passes when frames arrive, about 12.5 fps, and geometry in 40/40 frames.

The power-cycle budget is one for the whole session, and it is set aside for step 5. Steps 1-4
and 6 are low risk, step 7 medium, step 5 medium-high. Run step 7 after 6 only if no power cycle
was used, and step 5 strictly last, only if no power cycle was used before it.

| Step | What | Exact run | Look at | Stop if |
| --- | --- | --- | --- | --- |
| 0 | Baseline | health check | fps, coverage, IR mean in the summary | no frame -> reboot over USB, end the session's risky part |
| 1 | Live exposure over HID (value high, risk low-medium: Revo's exact messages over HID) | `SCANCRAFT_USB_LIVE_EXPOSURE=1 MODE_CHECK_EXPOSURE_AT=20:5000,40:3000 mode_check usb fullfield feature general 60`; once with the room lights on, once off | log `sent into the running Full-field stream over HID`; per-frame lines: frames keep coming after frames 20 and 40, IR mean and depth % change after 1-2 frames; then health check | frames stop after a write: let the tool end (25 s), reboot over USB, switch stays off |
| 1b | Same in the app | app with the switch, Full-field + **Feature** (not Marker: Marker passes take no live writes, the values wait for the next start), move the Exposure slider during a pass between 3000 and 5000 (values outside 3000-5100 µs are clamped live), Stop, Continue | camera view says the change applies now; app log lines as above, a few per drag (coalesced, at most about three a second); tracking continues | as step 1 |
| 2 | Full-field Dark / Face (medium value, low risk) | `mode_check usb fullfield feature dark 40`, then `face 40`, lights off | fps (Wi-Fi Dark 12.2-12.5), coverage vs General at the same scene | any start without frames |
| 3 | Global Marker two steps (medium-high value, low risk) | app over USB: Full-field + Global Marker, Capture Marker Map (~20 s), then one pass against it with Stop / Continue; health check | map size and refine RMS in the log; the pass tracks and lands in the map frame | capture finds < `MIN_MAP_MARKERS` markers: put more stickers in view, retry once |
| 4 | Hybrid with Revo's start (low-medium value, low-medium risk) | `SCANCRAFT_USB_HYBRID_REVO=1 mode_check usb hybrid feature general 60`, then `dark 40`, `face 40`; health check | log `USB depth camera: Y16 640x2560, native type … nominal 15.0 fps`; processed fps vs the device rate (run `examples/frame_intervals.rs hybrid` on a recording made with `SCANCRAFT_RECORD_DIR`) | no first frame -> reboot, stop Hybrid tests |
| 5 (strictly last) | VCSEL on the PAIR format (low-medium value, medium-high risk: Revo's UVC format, but our CGI still sets the four-slot geometry, twice the PAIR frame; Revo sends no display / format CGI over USB, HID §9.3; a mid-frame stall at close was a wedge trigger before) | `SCANCRAFT_RECORD_DIR=<data dir> SCANCRAFT_USB_VCSEL_PAIR=1 mode_check usb vcsel feature general 40`; health check after (the Full-field start sends `0x3001 6` first) | fps (Revo 19-21.5), geometry per frame; replay the recording offline to check `classify_pair` on real buffers (stereo, rectified?) | missing first frame or a stall: let the tool end, reboot / power-cycle (the budget set aside for this), no second try this session |
| 6 | Cross Lines + Marker, Dark preset (high value for the dark table, low-medium risk) | app over HID, 33 000 µs default, recording on, ~30 s on the dark table; Reflective on a shiny part if at hand; health check after each | "Calibrating the laser lines" finishes (80 pairings per family); markers tracked | calibration still stuck after 30 s: note it, no retries |
| 7 | Cross Lines + Color at 10 000 µs (low-medium value, medium risk) | `SCANCRAFT_LASER_FRAME_US=10000 mode_check usb cross color general 300`, then a handheld app pass; health check | fps, tracked share, no stall | any stall or missing frame: reboot, stop |
| later | Laser keep-open at 7000 µs (high value, medium-high risk) | only after `usb_restart` is wired: app with `SCANCRAFT_USB_LASER_KEEP_OPEN=1 SCANCRAFT_LASER_FRAME_US=7000`, Cross Lines + Marker pass 1, Stop, Continue, Stop, pass 2; last step of a session | rate stays ~104 fps after each resume; no display / format CGI in the capture record's commands after the first start | expect one power cycle; stop at the first hang |

## 5. Open points

- Wire the laser keep-open path (item 7) into `device.rs`. The stream task has to outlive Stop,
  and the next start has to hand it a new consumer and recorder.
- Wire the coverage-steered auto exposure once step 1 has passed: a decode-thread hook that sends
  through the same HID allowance, plus a "manual" flag when the user moves the slider.
- Hybrid's host speed: 93 ms per frame against the device's 47 ms (host stereo on 640x512 x10
  planes).
- Live exposure in Full-field + Marker / Global Marker (the user's passes): needs what Revo sends
  in Marker mode during a USB stream (a Revo Marker scan with slider moves, read from sdk.log),
  then either `0xb07 <the stream's fill level>` or no `0xb07`.
- Live gain over USB: only after Revo's log shows `0x903` during a USB stream, or a live check of
  its own.
- Live exposure beyond 5100 µs over USB: only after a measured live step (the frame time is
  7000 µs; above about 8 ms the USB rate halves).
- The PAIR format's display / format CGI (step 5): slot geometry, 512 rows, or none as Revo.
- `classify_pair` has only seen synthetic images. Check it on the first real PAIR buffers
  (step 5).
- Our Full-field start sends `0x3001 6` and `0x903 0x10`, and Revo's USB start sends neither.
  Harmless so far; untested whether leaving them out changes anything.
- The fusion-rule loss of points (921 k against 113 k on the evening pass) belongs to the
  parallel Full-field quality work, not to this report.
- Auto Turntable needs a BLE capture of Revo driving the turntable first.

## 6. Review fixes (2026-12-11, later)

An independent review of this branch found five problems; all fixed here, offline:

1. Live exposure in Full-field + Marker / Global Marker would have sent Revo's `0xb07 0` and
   switched off the fill LED that lights the markers (`streams/marker.rs`, `0xb07 34`). The live
   path is now limited to the plain Full-field stream (`device.rs::plain_full_field_stream`);
   live step 1b uses Feature tracking.
2. Live gain (`0x903`) is not in Revo's USB log during a stream (HID §9.1); the earlier text of
   this report, HANDOFF §3 and HID §5 said it was. Removed from the allowance; gain waits for
   the next start over USB; docs corrected.
3. The live exposure range was 100-42 000 µs (the slider goes to 20 ms, the frame time is
   7 ms). Now Revo's live 3000-5100 µs, both in the device clamp and in the allowance.
4. A slider drag spawned one send task per UI frame (~60 a second, ~180 HID blocks, unordered).
   The app now coalesces changes (`param_sender.rs`).
5. The VCSEL PAIR switch changes only the UVC format; the CGI still sets the four-slot geometry.
   Revo's log has no display / format CGI over USB to copy (HID §9.3). Step 5 is re-rated
   medium-high, runs strictly last, with the power-cycle budget set aside for it.
