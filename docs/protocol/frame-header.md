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
two down/up pairs 0.5 s apart. The first ▶ of the sequence is missing [?]: the user pressed it
after the capture was running, yet frames 1-244 of the recording (19.8 s) all carry `00`. Open
question for the next session: is the first press after a stream start (or the first ▶) lost? As decimal the four codes are 114 / 115 /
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

## 4. What the driver does (information only)

- `keys.rs::KeyWatch`, run on every decoded frame of a stream in `device.rs::start_stream`
  (every format and both links go through `DecodedFrame::key`):
  - the first two frames with a header set the starting value (like Revo); it is logged once as
    `scanner key field at stream start (an earlier press, not reported): ...`;
  - every later change of bytes 8..15 gives one info line
    `scanner key: b8=0x9e b9=0x00 b10..11=00 00 b12..15=61 70 d5 bd button=M dev_ms=... fmt 3/type 4 DepthIrPair 640x512 (was ...)`
    and one `ScannerKey { code, raw, device_ms }` on `ScannerDevice::key_events()`
    (`is_down()` = byte 9, `key_time_ms()` = bytes 12..15). A press gives two events: down, up.
- Nothing is sent to the scanner and nothing is done on a key; the app decides later (session
  plan: Play -> Start/Stop capture, + / − -> laser brightness or exposure, M -> which of the two).
- A press between two streams is not reported (the next stream starts with it latched). A
  repeated press of the same button is reported: level and time change with every press [C].
- Buttons work only while a stream (preview or capture) runs; while a stream starts they are lost.

## 5. Open

1. Done 2026-12-11 (+ = `0x73`, − = `0x8B`, level byte 9, press time bytes 12..15).
2. The button bytes in the JPEG-trailer header (Wi-Fi) and in the `DotsAndLines` USB format.
3. Revo's getter in `3DCamera.dll` (`parseFrameDataV3`, `getExtraInfo`/`getExtraInfExt`): the
   exact offsets and the meaning of bytes 4..7, 9 and 12..15.
