# POP 4 in-band frame header and the button field (2026-12-11)

Every depth-camera frame of the POP 4 carries a small header in band: the first bytes of the
first plane are overwritten by it (raw and QuickLZ frames), or it follows the JPEG end marker
(JPEG-coded frames). The driver reads it in `media.rs::parse_header` (`FrameHeader`). This note
gives the layout as far as it is known, with the evidence, and what the driver does with the
button field. [C] = confirmed from data or code, [H] = hypothesis, [?] = not known.

## 1. Where the header is, per stream format

| Stream (driver layout) | Link | Where | Status |
| --- | --- | --- | --- |
| Full-field HD (`DepthIrPair`, Y16 640x1024) | USB | offset 0 of the buffer (start of the z16 plane) | [C] every frame of two recordings (853 frames of the 2026-12-11 pass, 108 of a 2026-12-04 probe) |
| VCSEL Rapid (`IrSlotPairs`, Y16 640x1024) | USB | offset 0 | [C] 60 of 60 frames of a 2026-12-04 probe recording |
| Hybrid HD (`StripeSpeckle`, Y16 640x2560) | USB | offset 0 | [C] 105 of 105 frames of a 2026-12-04 probe recording |
| Cross Lines / Single Line (`JpegIrPair` over Wi-Fi, YUY2 1280x1024 over USB) | USB | offset 0 | [C] 2 996 of 2 996 frames (2026-12-11 laser pass), 197 of 197 (2026-12-04 probe) |
| Cross Lines + Color (`DotsAndLines`, Y16 2560x1024) | USB | offset 0 assumed | [?] no USB recording of this format checked |
| QuickLZ formats (Full-field, VCSEL slots on `camera_id=21`) | Wi-Fi | offset 0 of the first plane | [C] since 2026-11-01 (`captures/2026-11-01-media-stream-layouts.md`) |
| JPEG formats (laser `CPAIR`, Hybrid, lines + dots, VCSEL on `camera_id=33`) | Wi-Fi | after the JPEG EOI (`FF D9 'abcd'`) | [C] for the counter (`hybrid.md`, `laser.md`); the button bytes there are unchecked [?] |

Checked with the ignored test `keys::tests::the_button_field_of_a_real_recording` (driver
decoder, every frame) and a scratch scan of the raw packets (statistics per byte offset). The
recordings are private and stay out of the repository.

## 2. Byte layout

| Offset | Content | Status / evidence |
| --- | --- | --- |
| 0..3 | `abcd` magic | [C] every frame of every recording above |
| 4..7 | changes every frame; byte 7 takes only the 8 values `f8`..`ff` | [?] meaning unknown (not a counter: bytes 4..6 look random) |
| **8** | **key code of the last button press**, latched: repeated in every frame until the next press; `00` before any press | [C] 2026-12-11 Full-field pass: `9e` in all 853 frames; [C] zero in every other recording (no presses). [H] latching: the presses of that day happened in the unrecorded preview before the pass |
| 9 | **level**: `01` while the button is down, `00` after the release | [C] session 2026-12-11 13:32: every press gave a `01` change then a `00` change of the same code |
| 10..11 | `00 00` | [C] zero in every press seen |
| 12..15 | **u32 LE time of the last press or release, ms** on the scanner's clock (not the frame clock @20) | [C] + held about 3.4 s: down `e7 35 d6 bd`, up `42 43 d6 bd`, difference 3 419 ms; a short press 110-320 ms |
| 16..19 | zero in the depth and Hybrid formats; image-like values (`0f`..`12`) in the YUY2 laser frames and in the first VCSEL frame | [H] not written by the header in those formats (the plane's own pixels show through) |
| 20..23 | u32 LE device time, ms | [C] steps by the frame time in every format (e.g. ~34 ms in the laser pass at 33000 µs, ~47 ms in Hybrid HD) |
| 24..75 | f32 quaternion (w, x, y, z) @24, gyro @40, accelerometer (g) @52, Euler angles @64 | [C] on firmware v5.3.94 (unit quaternion, |a| ~ 1 g); all zero on v5.3.99 (IMU off) |

The driver blanks the first 128 bytes of the first plane before the image is used (`FRAME_HEADER_LEN`).

## 3. Key codes (Revo Scan)

From Revo Scan 6's `rvcore.dll` (research of 2026-12-11, key map at 0x1805f3b00, read twice):

| Code (byte 8) | Revo action | Button |
| --- | --- | --- |
| `0x72` | 1 | ▶ Play |
| `0x9E` | 2 | M |
| `0x73` (or `0x60`) | 3 | + |
| `0x8B` (or `0x55`) | 4 | − |

All four confirmed at the scanner on 2026-12-11 [C] (Full-field HD over USB, firmware
v5.3.99.20261010): the presses + − M ▶ ▶ (+ held) + − gave the codes `73 8b 9e 72 72 73 73 8b`
in that order, each as a down (`b9=01`) and an up (`b9=00`) change; ▶ pressed twice quickly gave
two down/up pairs: 670 ms from press to press (the interval the 1 s Play guard works on), 450 ms
from the first release to the second press. The first ▶ of the sequence is missing: the user pressed it
after the capture said it was running (`Ready` 13:32:04.5 in the app log), yet the scanner never
reported it. Checked offline on 2026-12-11 (`examples/frame_header_keys.rs --stats --all` on the
pass's `raw.bin`, which the transport records before any frame is dropped, and the app log):

- [C] All 808 frames carry the header; frames 1-244 (dev_ms 255 342-275 095, 13:32:00.26 to about
  13:32:20.0) have bytes 8..19 all zero, and no other header byte (4..7, 20..27) behaves
  differently there than in the rest of the pass. The first change of any key byte is the + down
  at frame 245.
- [C] No frame is missing there: dev_ms steps 56 / 102-115 ms in the POP 4's frame pairs from frame
  6 to 244; the only longer gaps are 509 ms at frame 5 (during the mode setup, before `Ready`) and
  215 / 477 ms at frames 504-505 (after the double ▶).
- [C] The field was zero at the start of the preview at 13:28:28 (dev_ms 43 613, the scanner had
  started about 44 s before) and at the start of the capture: the + at 13:32:20 is the first press
  the scanner reported since it started. The key time (bytes 12..15) runs with dev_ms (41 004 ms
  of dev_ms against 40 980 ms of key time between the first and the last press of the pass).
- [C] Our side cannot have swallowed it: the field is latched, so even a press whose frames our
  decode thread skipped would have left its code in every later frame of `raw.bin`, and the
  `KeyWatch` baseline covers only the first two frames (13:32:00.26-.31, before `Ready`).
- Hence the scanner did not put that press into its frames [C]. Why is not known [?]; one
  candidate is that the first press after the scanner starts is not reported (it was the first
  press since power-on). Tested on 2026-12-11 evening [C]: after a power cycle the first press (+
  during the preview, key time and dev_ms 54 884 ms after the scanner started) was reported and
  acted on. So "first press after power-on is dropped" is refuted; why the morning's first Play
  was missing is still not known [?].
- [C] A press while no stream runs (between a stop and the next stream start) is not reported
  as a press: the scanner only latches the field, and the next stream starts with it (logged as
  "an earlier press, not reported"). Seen on 2026-12-11: the second press of a quick double Play
  came 440 ms after the first, while the capture was stopping, and so did nothing (which is
  what the double press should do anyway).

A separate weakness of our own was found on the way and fixed: `KeyWatch` sees only the frames
the decode thread takes from the newest-frame slot (34 of the 808 frames of this pass were
replaced there unseen), so the down frame of a short press could be skipped and only the release
reported; with the app acting on the press that press would be lost. A release whose press was
not seen is now reported as press + release (§4). As decimal the four codes are 114 / 115 /
139 / 158, the Linux key codes `KEY_VOLUMEDOWN` / `KEY_VOLUMEUP` / `KEY_MENU` / `KEY_BACK`: the
scanner probably passes its `input_event` codes through [H]. The device-side check is session
block C (`usb_shell_ro keys`, `docs/guides/scanner-session-tools.md`).

How Revo reads a press [C, disassembly of `processKeysEvent`, rvcore 0x180113840, called once per
frame]: a virtual getter of the frame object fills a 12-byte record `{u32 code @0, i8 flag @4,
i32 value @8}`; the first two frames of a stream only store `flag * value`; afterwards a press
is acted on when `flag * value` differs from the stored one and `flag == 1`, and the code goes
through the key map. The getter lives in `3DCamera.dll` (`frameGetExtraInfo`,
`playFramFileProc::parseFrameDataV3`, `cs::getExtraInfo`), not yet disassembled. Mapping that
record directly onto header bytes 8..19 does not fit our data (byte 12 = `61` would be the flag,
not 1), so the getter translates the header somehow [?]. Until that is known the driver treats a
change of any of bytes 8..15 as a press.

## 4. What the driver and the app do

- `keys.rs::KeyWatch`, run on every decoded frame of a stream in `device.rs::start_stream`
  (every format and both links go through `DecodedFrame::key`):
  - the first two frames with a header set the starting value (like Revo); it is logged once as
    `scanner key field at stream start (an earlier press, not reported): ...`;
  - every later change of bytes 8..15 gives one info line
    `scanner key: b8=0x9e b9=0x00 b10..11=00 00 b12..15=61 70 d5 bd button=M dev_ms=... fmt 3/type 4 DepthIrPair 640x512 (was ...)`
    and one `ScannerKey { code, raw, device_ms }` on `ScannerDevice::key_events()`
    (`is_down()` = byte 9, `key_time_ms()` = bytes 12..15). A press gives two events: down, up.
  - a release whose press was not seen (the press frame was replaced in the newest-frame slot
    before `KeyWatch` looked at it) is reported as a press (level forced to 1, the release's time)
    followed by the release, with a log line saying so. "Seen" means the frame before held a down
    of the same code at most 30 s earlier on the scanner's clock (`RELEASE_WITHIN_MS`, agent/wifi's
    limit, kept in the driver since the integration): a later release is a new press whose down
    and the earlier release were both lost.
  - Buttons reach the app only while a stream runs (the field is in the frame headers). Over
    Wi-Fi the live preview does not restart on its own after a laser, VCSEL or Hybrid capture
    (`stream_status::auto_preview_after_stop`), so after such a capture Play on the scanner does
    nothing until Live Preview is clicked (or with `SCANCRAFT_WIFI_AUTO_PREVIEW=1`); the app says
    so in a toast at the stop.
- The driver sends nothing to the scanner and acts on no key. The app
  (`apps/scancraft/src/scanner_buttons.rs`, user's decision of 2026-12-11) acts on the press
  only, never on the release, and shows each action in a toast:
  - **Play**: during the live preview it does what Start Capture / Space do (the current setup
    and next-pass choice); when Start Capture would not start (`start_blocked`), when Scan Setup
    is open, or for the first capture of a session (Start Capture then opens Scan Setup) it starts
    nothing and the toast gives the reason. During a capture: Stop Capture. While a capture starts
    or stops, or the preview starts: ignored with a toast. A Play less than 1 s after the last
    one that started or stopped a capture, by the scanner's key time, is ignored (the double ▶ of
    2026-12-11: 670 ms press to press); an ignored or refused Play opens no such window.
    Behind any dialog or question (close / quit, Save Project, project lock, save conflict,
    recovery, unsaved recordings, AI models, Delete Marker Map), an open file dialog or another
    running operation it starts nothing ("answer the question on the screen first"); a refusal
    of the start itself (an AI model job) is toasted as well.
  - **+ / −** (user's decision of 2026-12-11): one step up / down of the setting they change now
    (`StepTarget`): **Exposure** (0.1-20 ms in 17 steps), **Gain** (1-10), **Laser power** (1-10,
    drivers that offer it) or **Laser exposure** (0.2-4 ms in 13 steps, the POP 4 laser modes),
    each through its Camera View slider's path (`change_camera` / `change_laser`), judged by the
    light source that runs (a continued pass's own): sent at once only during a capture and only
    where the link takes it live; over USB the value is kept and applies at the next start
    (`CameraControl::NextStart`, toast "· applies when the next scan starts"), never sent during
    the stream; during the preview it is for the capture's start. Clamped at the ends; holding
    the button is one step. Default, and after every stream start (preview, capture, Continue) or
    change of scan mode: what captures the points: the laser in Cross Lines / Single Line (also
    Cross Lines + Color), the exposure in Full-field HD / VCSEL / Hybrid HD; where that cannot
    change, the first setting that can; where none can, a toast says why (USB VCSEL and Hybrid
    keep their preset; a scanner that exposes itself).
    - The camera exposure counts as preset in the laser modes on both links: their exposure is
      the laser exposure `0xb08`, not the slider's `0x488 1` / `0x911` (the driver also ignores
      `DepthExposure` / `DepthGain` during a laser stream).
    - POP 4 laser settings, from laser.md §3, device-internals.md §4, modes.md and
      `streams/laser.rs` / `lines_dots.rs`: only the laser exposure `0xb08` [C] is offered
      (`DeviceParam::LaserExposure`, `ScanConfig::laser_exposure_us`, `LaserSetting::Exposure`
      200-4000 µs, the auto-exposure's range; per light source and tracking,
      `ScannerCapabilities::laser_settings`). Wi-Fi, plain laser stream (Cross Lines / Single
      Line with Feature or Marker tracking): live (Revo and our laser auto-exposure send it during
      a stream [C]); a value of the user's stops the automatic laser exposure for the rest of the
      capture, so Reset leaves it until the capture ends (disabled with the reason where it would
      only reset the laser). Cross Lines + Color (lines + dots stream): at the next start on both
      links, since a runtime `0xb08` in that stream was never seen from Revo [I]; that stream sets
      it once at its setup and has no automatic laser exposure, so it is never shown as
      "automatic" (only modes in `ScannerCapabilities::laser_exposure_auto` are: the plain laser
      stream on Wi-Fi, not with `SCANCRAFT_LASER_AUTO_EXPOSURE=0`). While the automatic one runs,
      the Camera View shows and + / − step from the value the stream holds now
      (`ScannerDevice::laser_exposure_now`). USB: at the next start, whose setup sends it anyway
      (a runtime `0xb08` stopped a USB stream on 2026-12-04). Not offered: a laser power (`DeviceParam::LaserPower` is still an error on the
      POP 4): `0x48d` (laser luminance) is known by value match only [I], already 255 in Cross
      Lines, and its effect on the lines was never measured; `0xb07` is the IR fill LED for the
      markers, not the lines; `0x910` is the frame time, which the laser modes set per link.
  - A press made while the capture is paused is reported when it is made: the transports read
    the button field of every frame as it arrives, before the pause check and before any
    newest-frame slot (`KeyTap`, agent/wifi). Play then stops the paused capture, as Stop Capture
    would. (Before that merge the press arrived with the first frames after Resume and the driver
    took those as a new starting value.)
  - One rule for a release whose press no frame showed (lost frames, a press shorter than a
    frame): the driver's `KeyWatch` reports the press first, then the release; the app acts on
    every down once and ignores releases.
  - **M** (user's decision of 2026-12-11): + / − change the next setting the mode offers in the
    Camera View, in its order (Exposure → Gain → laser settings → back), only settings + / −
    can really change; toast "Scanner button M · +/− now change: Laser exposure (0.95 ms)" ("·
    the only setting in this mode" when there is one, "(automatic)" while the POP 4's Wi-Fi laser
    auto-exposure still owns it: plain laser stream only, not Cross Lines + Color). During a
    capture the mode is the capture's own (Continue This Pass: the pass's, kept from the start),
    not the card's. The Camera View (settings always shown, no fold) marks the row
    with a highlight and an accent bar (`kit::marked`). No zoom.
- A press between two streams is not reported (the next stream starts with it latched). A
  repeated press of the same button is reported: level and time change with every press [C].
- Buttons work only while a stream (preview or capture) runs; while a stream starts they are lost.

## 5. Open

1. Done 2026-12-11 (+ = `0x73`, − = `0x8B`, level byte 9, press time bytes 12..15).
2. The button bytes in the JPEG-trailer header (Wi-Fi) and in the `DotsAndLines` USB format.
3. Revo's getter in `3DCamera.dll` (`parseFrameDataV3`, `getExtraInfo`/`getExtraInfExt`): the
   exact offsets and the meaning of bytes 4..7, 9 and 12..15.
