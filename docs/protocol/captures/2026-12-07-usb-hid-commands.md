# Shell commands over the HID interface (POP 4, USB, 2026-12-07)

Firmware v5.3.99.20261010, Windows 11, Windows' own drivers, scanner on USB. Code:
`crates/scancraft-driver-revopoint/src/usb/hid.rs`, `usb/windows.rs::HidCommands`,
`usb/shell.rs::UsbShell::with_commands`. First check: `examples/usb_hid_check.rs`.

## 1. Why: Revo never uses extension-unit selector 7 for a POP 4 [C]

Until 2026-12-06 our USB driver sent every shell command, `echo s … > /dev/rk_preisp` included,
as a 60-byte SET on extension-unit selector 7 (the route All3DScan published). Laser starts over
that route wedged the extension unit about one run in four (§3; earlier events in
`2026-12-04-usb-modes.md` §6). Revo Scan sends the same DSP messages over USB without trouble, so
we read how it sends them. Static analysis of `C:/Program Files/Revo Scan 6/3DCamera.dll` (image
base 0x180000000; file date 2026-10-26), each claim checked by a second reader who tried to refute
it, plus Revo's own log:

- `cs::CameraDevice::executeCommand` (0x1813394e0) runs every short shell command. Commands longer
  than 60 characters go to `executeLongCommand` (`cmp rax,3Ch; jbe` at 0x18133950a). Shorter ones:
  `cs::isSupportHidPropertySetGet` (0x1812ef9b0) decides. It returns true for camera type >= 0x16
  and the POP 4 is type 0x20 (from the 17-character serial's model code; Revo's log says
  `POP4/POP4 Pro type[32]`). True: the command goes to `hidExecuteCommandImpl` (0x181340cc0) as a
  HID output report, with no fallback. Only when it is false does the code SET selector 7
  (0x181339676 `mov r9d,7`, 0x181339684 call `cs::setXu`).
- Revo's `%LOCALAPPDATA%/Revopoint/RevoScan6/logs/sdk.log` of a USB session (2026-12-05, device path
  `usb#vid_2207&pid_110c`): the laser setup's `0x910`, `0x911`, `0x48d`, `0xb08`, `0xb07` each go
  out as `Set property extension type : FFFF` followed by
  `hidExecuteCommandImpl not get cmd response data` (the no-response branch, source line 3232),
  about 11 ms apart. Over the whole log: 963 HID commands, 0 selector-7 commands (`pcCmd:` lines).

So "Revo sends the same messages without wedging" never said anything about selector 7.

## 2. The report [C static, confirmed live §3]

`hidExecuteCommandImpl` builds one report and hidapi's `hid_write` (0x181355220) sends it with
`WriteFile` on the HID interface (`MI_04`, interrupt OUT `0x01`), waiting up to 5 s:

| Offset | Bytes | Content |
| --- | --- | --- |
| 0 | 1 | report id 0 |
| 1 | 4 | magic `5A 5A 5A 5A` |
| 5 | 4 | u32 LE `0x10000101`: `TRANS_CMD` 0x101, ORed with 0x10000000 "no response" for camera types 0x16-0x26 and 0x28-0x2a |
| 9 | 32 | not written by Revo (stack garbage); we send zeros |
| 0x29 | 4 | u32 LE command length + 1 |
| 0x2d | n+1 | the command, NUL-terminated (at most 60 characters, see above) |

padded with zeros to the interface's output report length; on this scanner **1025 bytes** (report
id included, `HidP_GetCaps`). With "no response" the device sends nothing back and Revo reads
nothing. Commands are serialised under a lock (`Camera::setPropertyExtension`). Revo's spacing:
10 ms after each laser setting, `Sleep(200)` before and after `0xb04 1` (its log shows ~250 ms
around `0xb04 1`, ~50 ms around `0xb04 0`), 50 ms after a runtime `0xb08`.

Not copied: Revo's stop sends a `stream_notify_param` (HID property 0x10 on a POP 4, then 100 ms);
its format is not known, so nothing is sent (open). Revo's long commands write
`/tmp/webroot/tmpCmd.sh` through a file-write method, then `chmod` and `sh`; ours append script
pieces with `printf` (each piece now one HID report) and read the script back through the file
channel before running it.

## 3. Results

### First HID command (09:03 UTC) [C]
`usb_hid_check`, no stream: the HID interface of the same composite device opened with read/write
access; `echo <token> > /tmp/.hidcheck` as one report was taken in 1 ms and read back through the
file channel after 56 ms; `rm` ran; `get_sn` through the driver's USB control with every command
block as a report took 284 ms (~470 ms over selector 7). Health check (Full-field HD + Feature,
20 frames) over HID: 20 tracked, 12.8 fps.

### Cross Lines + Marker, 12 runs in a row (09:04-09:17 UTC) [C]
The test that wedged about one run in four over selector 7 (§4): `mode_check usb cross marker
general 300` twelve times, a Full-field health check after each, the same build otherwise.
**12 of 12 clean**, every health check 20 of 20 tracked. Setup 9.7-10.2 s to the first frame (14 s
over selector 7, 29 s with the pacing tried on 2026-12-06), 12-20 fps delivered, laser geometry in
279-300 of 300 frames. The "extension unit SET 7 refused … retrying" at every start is gone (a
SET 1 of the file channel is still refused once right after connecting and accepted on retry).
At the selector-7 rate, twelve clean runs in a row has a chance of about 3 %. Logs:
`<data>/recordings/2026-12-07-usb-hid/mc-repeat/`. The turntable was not running for this test
(it only checks the transport).

## 4. The selector-7 wedges this replaces (2026-12-04 to 2026-12-06)

Every extension-unit death on record was a laser light source over USB with commands on selector
7: six events on 2026-12-04/05 (`2026-12-04-usb-modes.md` §6) and five on 2026-12-06 (same note,
§10). Pacing the messages (5 s apart), cutting each to one block (`preisp_direct`) and dropping the
colour stream did not stop them. Whether the cause is selector 7 under a laser stream or something
the HID route also avoids (fewer control transfers on EP0, no `zx_cmd.cgi` per message) is not
separated; what changed is the route, and the route is Revo's.

## 5. Rules

- Only `TRANS_CMD` reports with the "no response" flag go to the HID interface, at most 60
  characters each, one at a time. Nothing else is written to it and nothing is read (no probing;
  `docs/architecture/usb-transport.md` §5).
- `SCANCRAFT_USB_COMMANDS=xu` puts the commands back on selector 7 (for comparison only). If the HID
  interface cannot be opened the link logs a warning and uses selector 7.
- The USB rule (`2026-12-04-usb-modes.md` §6a) is unchanged by default: no control traffic during
  a stream beyond the start and stop sequences, whatever the route. One exception exists behind the
  test switch `SCANCRAFT_USB_LIVE_EXPOSURE=1` (2026-12-11, not yet run live): over HID only, the
  Full-field exposure writes Revo sends into its own USB Full-field stream (§9.1: `0x488 0|1`,
  `0x911 <us>` within the 3000-5100 µs Revo sent, `0xb07 0`; `control::full_field_camera_write`),
  and only into a plain Full-field stream (not Full-field + Marker / Global Marker, whose setup
  lights the markers with `0xb07 34`). Everything else stays refused: the gain `0x903` (not in
  Revo's USB log during a stream), `0xb08`, longer exposures and queries.

## 6. Full-field after VCSEL: no depth until the projector type is selected [C]

The first app runs of VCSEL over USB were followed by Full-field health checks that streamed
(20 of 20 frames, the extension unit and HID fine) but with **no depth** (geometry in 0 of 20,
IR mean ~30 instead of ~45). It lasted across starts until a Cross Lines run. Isolated with
one-message variants before the Full-field setup, each after a fresh VCSEL run:

| Before the Full-field setup | IR mean | Depth |
| --- | --- | --- |
| nothing | 30 | 0 / 20 |
| `0x48d 255` | 63 (7 % saturated) | 0 / 20 |
| `0x3001 6` | 46 | 20 / 20 |
| `0x3001 6` alone (new VCSEL run first) | 46 | 20 / 20 |

So VCSEL's `0x3001 12` (`ZX_SPECKLE`) survives the change to format 3, whose own type is 6
(`ZX_ELECTROSTATIC`, `device-internals.md` §3); Revo's Full-field start does not select it. The
Full-field and marker setups now send `0x3001 6` first (`streams/full_field.rs::SELECT_PROJECTOR`);
checked live: VCSEL, then a plain Full-field start, 20 of 20 frames with depth. Probably the same
over Wi-Fi (the DSP is the same); not checked there. Hybrid after VCSEL not checked.

## 7. Live app runs of every laser and VCSEL mode over HID (rotating turntable) [C]

`scancraft --auto`: connect over USB, set the mode, first pass, Stop, Continue, Stop, a second
pass, Stop, save; a Full-field health check before the first run and after each. Turntable
turning (~1.7°/s), markers on it, unmarked objects on it, static desk around. Raw recordings
kept outside the repo: `<data>/recordings/2026-12-07-usb-hid/modes` and `modes2` (about 10 GB).
The Cross Lines + Color and VCSEL runs of `modes` used 25 s segments, shorter than their ~25 s
setup, and captured nothing; `modes2` repeated them with 50 s segments.

| Mode | Pass 1 (with Continue) | Pass 2 | Tracked | Pose rotation, pass 1 |
| --- | --- | --- | --- | --- |
| Cross Lines + Marker | 192 frames | 120 | 99 % / 98 % | 35.5° |
| Cross Lines + Global Marker | 173 | 111 | 98 % / 98 % | 34.2° |
| Cross Lines + Color | 269 | 133 | 100 % / 100 % | 0.4° |
| Single Line + Marker | 197 | 117 | 98 % / 97 % | 35.4° |
| Single Line + Global Marker | 187 | 124 | 97 % / 97 % | 34.9° |
| VCSEL + Feature | 41 | 20 | 100 % / 100 % | 1.1° |
| VCSEL + Color | 44 | 22 | 100 % / 100 % | 0.1° |

Every health check passed (20 of 20 tracked); no wedge in any of the seven runs, the 12-run test
(§3) or the projector tests (§6): about 30 laser / VCSEL starts and stops over HID on 2026-12-07
without one.

What the table shows and what it does not:
- The marker modes track the turntable: the markers turn with it, and the poses turn ~35° in the
  21 s of pass 1, as the turntable does.
- Color and Feature tracking align against the static desk, so their poses stay still while the
  object turns. These runs show that the modes capture, Stop / Continue and save over USB, not that
  they track a moving object: that needs a moving scanner (not tested over USB). The fused clouds
  of these passes are scattered strokes or blobs, as expected for a turning object.
- VCSEL over USB delivers ~1.9 fps (device-limited, §4 of `2026-12-04-usb-modes.md`): stereo
  geometry in 60 of 60 frames (25-31 k points per frame) in `mode_check`, but too slow for a moving
  scene. It stays off over USB in the capability table (`modes::pop4_modes_usb`).
- From these runs Cross Lines and Single Line are offered over USB (`modes::USB_AWAITING_LIVE_CHECK`
  is empty).

## 8. Replays of the §7 recordings (`scancraft --replay-pass`) [C]

All 14 passes of §7 replayed headless with the release build (output outside the repo:
`<data>/eval/2026-12-07-usb-replay/`).

- **Single-session passes with marker or Feature tracking** (the four marker modes' pass 2, VCSEL +
  Feature pass 1 and 2): identical to the live run, 0.000 mm / 0.000° on every frame.
- **Continued passes** (pass 1 with Stop / Continue) differed in their first session: the replay
  stayed idle ~1.5 s longer, then 37-40 frames were in another state (up to 28 mm). Cause, not
  USB-specific: every session start *replaced* the pass's calibration file list with the device's
  files (`apps/scancraft/src/capture.rs`), so the Continue session dropped
  `laser_planes-0.json`, the planes session 0 started with, and the replay calibrated them online.
  Fixed (the device files are merged in) with the test
  `a_continued_session_keeps_the_planes_the_first_one_started_with`. The four marker recordings
  and Cross Lines + Color were repaired by hand (session 1's planes copied as
  `laser_planes-0.json`, `capture.json.bak` kept): all four marker passes then replay identically,
  0.000 mm on all 173-197 frames.
- **Colour tracking** (Cross Lines + Color, VCSEL + Color) still differs: median 0-1.2 mm, max
  4-26 mm, no frame in another state. Live, a depth frame gets the colour frame that has
  *arrived* within the tolerance (`ColorSync`); the replay has the whole colour recording and can
  pair one live did not have yet. `tracking.csv` does not log the colour time stamp used, so these
  passes cannot replay exactly (open; not USB-specific).

## 9. Revo's own USB session of 2026-12-08 (sdk.log), read 2026-12-11 [C]

Revo Scan 6's `%LOCALAPPDATA%/Revopoint/RevoScan6/logs/sdk.log` (read only; the device serial in
it is replaced by `<SERIAL>` in every quote) holds a full USB HID session of this POP 4 on
2026-12-08 18:29-18:50 local time. Every DSP message goes through `hidExecuteCommandImpl` (the HID
route of §1). Times are the log's.

### 9.1 Full-field HD: exposure changes during the running stream, no wedge

- 18:36:34 `enter start stream(depth) width:640,height:512,fps:15,format:3` (Z16Y8Y8 = our Y16
  640x1024), RGB at 18:36:40. Setup: `0x707 200 600` (generic, before RGB), `0x488 0`,
  `0x911 3000`, `0xb07 0`, `0xb11 11000`, `0x910 7000`, `0x911 3000`, `0xb07 0`, `0xb03 0`,
  `0x707 250 500`, `0x705 10`, `0xa04 0`, `0xb04 1`. **No `0x903`** for General and no
  `0x3001` (ours sends `0x3001 6` first, §6, and `0x903 0x10`).
- During the stream, as the user moved the exposure slider: 18:36:46 `0x488 1` / `0x911 4600` /
  `0xb07 0`; 18:36:57 `0x488 0` / `0x911 3000` / `0xb07 0`; 18:37:20 `0x488 1` / `0x911 5100` /
  `0xb07 0`; 18:37:22 `0x911 4600`; 18:37:25 back to `0x488 0` / `0x911 3000`. The stream kept
  running; stop at 18:37:30 (`0x483`), `0x481 1`, then the streams were closed.
- Rate: sensor `-3` and RGB `-1` 11.0 fps (18:36:50, the 10 s with the 4.6 ms exposure), then
  12.3-12.5 fps. So **about 12.5 fps is the device's own Full-field rate over USB**; ours is
  12.4-12.6 (device counter of the 2026-12-11 passes).
- What Revo sends live in Full-field + Marker / Global Marker over USB is not in this log (the
  session above is a plain Full-field stream with `0xb07 0` in its own setup, no `0xb13` / `0xb01`). Half of the frames repeat the previous IR
  images (`examples/frame_intervals.rs`: 372 of 745 on the 2026-12-11 evening pass), as on Wi-Fi.
- Revo also queries over HID during streams (`getPropertyExtension Type=0B08` -> `HID get
  InternalData Type = 14`), which we never do.

### 9.2 Hybrid HD: Revo's USB start, 21.2 fps

- 18:35:39 `format:267` (S64Y8Y8 = our Y16 640x2560) at 15 fps nominal; setup 18:35:46-48:
  `0x48d 80`, `0x488 0`, `0x911 3000`, `0xb1b 65`, `0xb11 11000`, `0x910 7000`, `0x911 3000`,
  `0xb1b 65`, `0xb1c 18000`, `0xb04 1`, `0xb03 0`, `0xb04 1` (no `0x903`, no `0x707 250 500`).
- 17.9 fps in the first 10 s, then 21.2 fps (sensor `-267` and RGB `-1`, 18:36:06).
- Our 2026-12-04 Hybrid recording (`usb-probes/rec-hybrid`, 105 frames) has device-counter
  steps of 47 ms in 79 of 104 cases (`examples/frame_intervals.rs`): the scanner delivered
  ~21 fps to us too. The 10.6 fps and "~94 ms interval" of `2026-12-04-usb-modes.md` §2 are the
  frames the host processed (93 ms per frame of host stereo and tracking in `mode_check`; the
  newest-frame hand-off skips every other one).

### 9.3 VCSEL Rapid: the `PAIR` format at 640x512, ~19-21 fps

- 18:34:57 (and 2026-11-17 18:56:53): `enter start stream(depth) width:640,height:512,fps:15,
  format:4`. Between that line and `startStream ok` (18:34:59.449) Revo sends nothing to the
  scanner: no display / format CGI and no DSP message. None of Revo's USB starts of 2026-12-08
  (formats 267, 4 at 1280x1024, 4 at 640x512, 3) sends a display / format CGI; the only
  `set_display_*` / `set_depth_output_fmt` lines in the whole log are a Wi-Fi session of
  2026-08-03. Our USB start sends them every time, and with `SCANCRAFT_USB_VCSEL_PAIR=1` it would
  still send the slot geometry (`set_depth_output_fmt` 1, display type 2, 640 x 1024 rows) while
  the UVC format is the 640x512 pair: the device may be set up for frames twice the negotiated
  size. Whether ours works on the PAIR format with that CGI, with 512 rows or without it is open. Format 4 is `PAIR` in the SDK's list; at 640x512 it is UVC YUY2 640x512 (memory
  pool block 655361 bytes = 640x512x2: two y8 planes). We open Y16 640x1024 (four slots), where
  the device sends a new image only every 1.1 s.
- Setup (18:35:02-04): `0x3001 12`, `0x48d 80`, `0x488 1`, `0x911 666`, `0xb08 1366`,
  `0xb11 11000`, `0x910 50000`, `0x911 666`, `0x48d 100`, `0xb08 1366`, `0xb04 1`, `0xb03 0`,
  `0xb04 1` (the 2026-11-17 session also `0x903 0x20`). During the stream `0x910` steps
  45000-90000 as its auto exposure.
- Rate: 21.5 fps (sensor `-4`) and 20.2 fps RGB at 18:35:12, 21.4 at 18:35:22; the 2026-11-17
  session 19 fps. Driver: `usb::frames::vcsel_pair_from_uvc` behind `SCANCRAFT_USB_VCSEL_PAIR=1`
  (not run live, VCSEL stays off over USB).

### 9.4 Laser lines: pause and resume on the open stream, 104.5 fps, no RGB

- 18:37:44 `format:4` at 1280x1024 (our YUY2 raw pair). Setup 18:37:49-51: `0x707 200 600`,
  `0x3001 7`, `0xb03 0`, `0x488 0`, `0xb07 38`, `0xb03 0`, `0xb13 0`, `0xb01 1`, `0xb04 1`,
  `0xb01 1`, `0x910 7000`, `0x911 500`, `0x48d 255`, `0xb08 951`, `0xb07 38`, `0xb04 1`. Ours
  (`streams/laser.rs`) differs in `0x903 0x10` (Revo sends none), fill LED 120 (Revo 38), and
  Revo's repeats (`0xb03 0`, `0xb01 1` after the gate, `0xb07` at the end).
- 104.4-104.6 fps for minutes (sensor `-4`), with `0xb04 0` / `0xb04 1` toggled over HID many
  times during the stream (18:34:00-18:34:43) and no wedge.
- **Pause / resume without closing the stream:** 18:39:44 `0x483`; 18:40:30-34 the whole setup
  again (twice), then `0x701 1`; 104.6 fps again 10 s later. The same at 18:42:02 / 18:43:30.
  While paused frames kept coming slowly (484 frames in the 55 s around the pause). Our Stop
  closes the stream (`close_stream_all`) and every start reopens it with display / format CGI.
  Design and pure plan: `streams/laser.rs::usb_restart` (not wired, report 2026-12-11 item 7).
- No `start stream( rgb)` after the laser starts of 2026-12-05 16:59:54 and 2026-12-08
  18:37:44: over USB Revo's laser marker scans have no colour stream either (ours is off there
  too, `device.rs::laser_texture_off_over_usb`). Its VCSEL, Hybrid and Full-field starts each
  open RGB.

