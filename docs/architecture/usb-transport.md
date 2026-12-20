# POP 4 over USB: plan (2026-12-01)

Status: **phases 0–2 done (2026-12-01); phase 3 done for Full-field HD (2026-12-03)**.
- Phase 3 (`docs/protocol/captures/2026-12-03-usb-phase3.md`, `src/usb/windows.rs`): discovery
  lists the POP 4 over USB, `connect` opens it on Windows' own drivers, and Full-field HD with
  Feature or Marker tracking runs through `mode_check`:
  - 12.6 fps, 0 lost;
  - preview and scan on one connection;
  - first frame after ~6 s;
  - a USB recording replays offline.
  Colour and the other light sources are refused over USB with a message. The app lists and
  uses the scanner unchanged (scripted app run: find, connect, preview, scan, save, exact replay).
- 2026-12-04 (`docs/protocol/captures/2026-12-04-usb-modes.md`): exposure and gain work over USB;
  **Hybrid HD runs over USB** (Y16 640x2560, 10.6 fps, tracked) and is offered; VCSEL gives ~2 fps
  in another layout (refused); the laser lines stream raw at ~43 fps and then **reset the
  scanner** (refused unless `SCANCRAFT_USB_LASER=1`; a power cycle was needed); **colour works**
  next to a running depth stream (Wi-Fi packet format, pairs by device time) and is on, with Color
  tracking, for Full-field and Hybrid.
- 2026-12-06: **the laser-line modes decode over USB but are not offered yet** (Cross Lines +
  Marker / Global Marker / Color, Single Line + Marker / Global Marker; capture note 2026-12-04
  §6-§8a): the resets came from `0xb08` sent during the stream, not from the data rate, and the
  laser setup sends no control query once a stream runs (laser auto exposure off). They wait in
  `modes::USB_AWAITING_LIVE_CHECK` until `set_parameter` refuses control commands during a USB
  stream (the app's Exposure / Gain sliders, brief `docs/tasks/2026-12-06-usb-modes.md` §1) and
  each has run live in the app; `SCANCRAFT_EXPERIMENTAL_MODES` starts them for those runs. VCSEL
  stays refused (~2.3 fps; its USB layout is decoded now, `media::slot_pairs`, but not run live).
  One place decides what runs over USB: `modes::pop4_modes_usb`; the transport's stream check
  (`modes::usb_refusal`, used by `UsbMedia::supports`) follows it, and `SCANCRAFT_USB_LASER` is
  gone.
- Phase 0 (`docs/protocol/captures/2026-12-01-usb-probe.md`): both cameras, the extension unit and
  the file channel work on Windows' own drivers; the calibration reads over USB.
- Phase 1 (`docs/protocol/captures/2026-12-01-usb-streams.md`): selector 7 is a root shell, the
  scanner's own `zx_cmd.cgi` runs from it (so the whole Wi-Fi control API works over USB), and
  Full-field HD gives on-device depth over UVC at ~12.7 fps with Wi-Fi accuracy (cylinder fit on a
  can 0.19 mm RMS). Open then: colour (no frames yet; works since 2026-12-04 next to a depth
  stream), Hybrid 640×2560 (stalls; works since 2026-12-04), a flat-target check.
- Phase 2 (this note): the Wi-Fi code is split behind two small traits so the mode logic in
  `device.rs` / `streams/` is transport-independent, and everything of the USB link that needs no
  Windows API is implemented and unit-tested. The Windows Media Foundation / KS binding is phase 3.

Before phase 3, ScanCraft found the POP 4 only over the network (`discovery.rs`, UDP
`{intent:0}` to port 8080), and `RevopointDriver::connect` refused `DeviceTransport::Usb`. Since
phase 3, on Windows, `discover` lists USB scanners first and `connect` opens them.
Tags as elsewhere: [C] confirmed (with evidence), [S] stated by a published source, not checked by
us, [I] inference.

## 1. What is known

### On this PC (Windows 11, firmware v5.3.99, 2026-12-01) [C]
`Get-PnpDevice` / `DEVPKEY_Device_Service` with the scanner plugged in:

| Interface | Windows name | Driver |
| --- | --- | --- |
| `USB\VID_2207&PID_110C` (composite, bus name `REVO_PRODUCT`) | USB composite device | `usbccgp` |
| `MI_00` | Camera `POP4-REVO-DepthCam` | `usbvideo` (inbox UVC) |
| `MI_02` | Camera `POP4-REVO-RGBCam` | `usbvideo` |
| `MI_04` | HID (Windows calls it a "HID barcode reader") | `HidUsb` |

- No network adapter appears (no RNDIS / ECM interface), and a `{intent:0}` probe to the LAN,
  `192.168.179.1`, `192.168.3.99` and `255.255.255.255` got no answer. So the network code cannot
  be reused as it is: USB is a different transport, not "Wi-Fi over a cable".
- The USB serial number is the device serial (keep it out of commits and logs, as for Wi-Fi).

### Published (All3DScan, Linux, MIT; `docs/protocol/RE_NOTES.md`, read 2026-12-01) [S]
Only part of that page was read verbatim; the rest came through a summary. Treat as leads.

- Interfaces 0/2 are UVC VideoControl (depth / RGB), 1/3 VideoStreaming, 4 HID (interrupt OUT
  `0x01`, IN `0x83`). The HID channel answered nothing they tried. (It takes Revo's shell-command
  reports, which ask for no answer: see "HID commands" below.)
- **Vendor control = UVC extension unit**, GUID `C2211A6D-787E-3C4A-AC06-7E434B676F9A`, unit id 4,
  on interfaces 0 and 2:
  - selector 7 (60 bytes, NUL-padded ASCII): command channel. Register writes are
    `echo s <reg> <val> > /dev/rk_preisp`, the same `rk_preisp` messages our Wi-Fi driver sends
    through the CGI (`control.rs::preisp`, `docs/protocol/device-internals.md`).
  - selector 1 / 2: **read-only file channel**. SET 1 `[0x01, path, NUL]` opens, GET 2 returns
    `[len LE32 <= 56, data]` until `len == 0`, SET 1 with zeros closes. Used for
    `/data/camparam/camparam.yaml` and the other calibration files we already parse.
  - selector 6: firmware string (read-only). selector 10: an "arm" write `01000000` before
    streaming. **SET on selectors 4 and 5 disconnected the device**: never write them.
- Depth camera formats: MJPG 1280×1024; YUYV 1280×1024 / 640×512; **Y16 640×512, 640×1024,
  640×2560, 1920×512**. RGB camera: MJPG 1280×1024. Measured 1.5–7.4 fps (15 advertised).
  [C, ours] The depth camera also offers **Y16 2560×1024**, the four 1280×1024 planes of Cross
  Lines + Color (`depth+sp+ls`); it works (2026-12-04/05, 70 ms frame time at `0x910 33000`,
  colour paired on every frame). Which UVC format each mode uses: `usb/frames.rs::uvc_format`.
- Y16 640×2560 = ten 320×512 images (right camera 0–4, left 5–9; 0–3 / 5–8 fringes, 4 / 9
  speckle). All3DScan computes depth **on the host** (census + SGM on images 4 and 9). Whether the
  device can also deliver its own depth over USB, as `fmt 3 / type 4` does over Wi-Fi, is not
  known.
- Pitfalls: two `0x911` writes with no frame in between stop the stream (keep 6 frames apart);
  `0xb04 1` only takes effect about five frames after stream start; open/start can "succeed" on a
  dying device (wait for a first frame); leaving blue/speckle mode or a USB reset re-enumerates
  the device (40–45 s); the XU can be missing for a few seconds after plug-in.

### HID commands: Revo's route for a POP 4 (2026-12-07) [C]
Revo Scan never uses selector 7 for a POP 4: every shell command of up to 60 characters goes to
the HID interface (`MI_04`) as one `TRANS_CMD` output report (magic `5A5A5A5A`, `0x10000101` =
command with "no response", length, NUL-terminated text, padded to the 1025-byte output report);
selector 7 is its route for cameras without HID support. The driver now does the same
(`usb/hid.rs`, `usb/windows.rs::HidCommands`); file reads stay on selectors 1/2. Laser starts that
wedged the extension unit about one run in four over selector 7 ran 12 of 12 clean over HID.
Evidence and results: `docs/protocol/captures/2026-12-07-usb-hid-commands.md`.

### Telling a POP 4 apart from other `2207:110C` cameras (2026-12-16)
USB VID/PID `2207:110C`, the product string `REVO_PRODUCT`, depth on `MI_00`, the extension-unit
GUID and a HID interface on `MI_04` are **not** unique to the POP 4: the Revopoint MetroX shares
all of them. Sending POP 4 shell commands, file-channel writes or `rk_preisp` register writes to
another camera can wedge or damage it.

`src/usb/identify.rs` (`classify`, `list_pop4`, `open_pop4`) therefore gates every USB path:
- **Deciding signal:** `MI_00` native `Y16 ` frame sizes (`MF_MT_FRAME_SIZE`). The POP 4 offers
  `640x512`, `640x1024`, `640x2560`, `1920x512` (and `2560x1024` on firmware `v5.3.99`); the MetroX
  offers `800x600`, `1600x1200`, etc. (disjoint sets). Empty, incomplete, mixed or foreign Y16
  sizes are never POP 4, regardless of firmware.
- **Conflict guard (read-only XU selector 6):** queried only during `open()`. If the firmware major
  belongs to a known non-POP 4 `2207:110C` product (`NON_POP4_FIRMWARE_MAJORS`, currently `v2.x`
  for MetroX), `classify` refuses as `NotPop4` before HID is opened. POP 4 Y16 sizes with `v5.x`,
  a future/unseen major (e.g. `v6.x`, logged once at `info`), empty or unreadable selector 6
  continue as `Pop4`, so a future POP 4 firmware update never locks out USB.
- `list()` runs only read-only Media Foundation enumeration (no HID, no XU, no shell) and omits
  non-POP 4 `2207:110C` cameras with one `info` log line so other drivers can claim them.
- `open()` re-checks Y16 sizes first (before touching XU or HID) and then read-only XU selector 6
  (before opening HID or returning a handle); an explicit serial or saved transport cannot bypass
  the check. `HidCommands::open` is private to `windows.rs`, and `examples/usb_probe.rs` applies
  the same check before any XU write.

### Revo Scan [C from earlier analysis, `docs/protocol/overview.md`]
Revo Scan 6 drives USB on Windows through Media Foundation (`sensor-windows.cpp`) and reads XU
data with `KsProperty` (`getXuData`), on the inbox drivers. So Windows exposes everything the
driver needs without a custom driver.

## 2. Approach

**Keep Windows' own drivers.** Video through Media Foundation (`IMFSourceReader` on the two
camera symbolic links), vendor control through `IKsControl::KsProperty` with a `KSP_NODE` whose
property set is the XU GUID, `Id` = selector, `NodeId` = the extension-unit node found with
`IKsTopologyInfo`. Rust: the `windows` crate (Media Foundation, KS, SetupAPI features).
Not chosen: WinUSB/libusb via Zadig, which replaces `usbvideo`, breaks Revo Scan and the Windows
camera stack, and needs a user-side driver install.

**One driver, two links.** Today `RevopointDevice` talks to `Control` (HTTP CGI) and opens
`zx_media.cgi` streams directly. Split that behind a small internal trait so the mode logic in
`device.rs` / `streams/` stays shared:

```text
trait Link {
    async fn preisp(&self, args) -> Result<()>;           // Wi-Fi: CGI   USB: XU selector 7
    async fn download(&self, path) -> Result<Vec<u8>>;    // Wi-Fi: CGI   USB: XU selectors 1/2
    async fn open_depth(&self, setup) -> FrameStream;     // Wi-Fi: zx_media   USB: MF depth camera
    async fn open_color(&self) -> FrameStream;            // Wi-Fi: zx_media   USB: MF RGB camera
    fn caps(&self) -> LinkCaps;                           // e.g. no shell output, no IMU port over USB
}
```

After phase 1 the USB link is simpler than first thought [C, streams note]:
- **Control:** every `zx_cmd.cgi` query runs over USB as
  `cd /vendor/usr/bin; REQUEST_METHOD=GET QUERY_STRING='<query>' ./zx_cmd.cgi > /tmp/q.txt` through
  selector 7 (write-only, 59 bytes per block; longer commands via a script written in pieces), with
  the answer read back through the file channel. So `Control` can keep all its queries and only
  swap how one query is executed (HTTP GET vs. shell + file read).
- **Stream format:** opening a UVC type does not select the output format; the start order is the
  Wi-Fi one (display type, `set_depth_output_fmt`, open the stream, trigger mode, wait for a frame,
  DSP messages), only step "open `zx_media.cgi`" becomes "open UVC type N". Y16 sizes map onto the
  device's display layouts (640×1024 = Full-field `depth+ir`, the same bytes as over Wi-Fi without
  the packet framing / QuickLZ).
- IMU: off on this firmware anyway (`has_imu` false); no USB path needed now.

## 3. Phases

Each phase ends with a short note in `docs/protocol/captures/` (evidence: commands, frame
numbers, timings) and a go / no-go.

0. **Read-only probe** (`examples/usb_probe.rs`, no streaming, scanner left as it was). **Done 2026-12-01**, see the capture note; Wi-Fi byte comparison still open.
   Find the device by VID/PID; list both cameras' media types (confirm the Y16 sizes on Windows);
   find the XU node; read selector 6 (firmware); read `camparam.yaml` through the file channel
   and compare it byte for byte with the Wi-Fi download (`Control::download`). Also read, via
   the file channel, whether the device kernel offers a USB network gadget (`/proc/config.gz`
   or `/sys/kernel/config/usb_gadget`), which would be the alternative in section 4.
   *Exit:* calibration identical over both links.
1. **Streams.** Open the depth camera at each Y16 size and the RGB camera, dump a few hundred
   frames to the data folder (outside the repo), record fps and layout; send the Full-field HD
   register sequence through selector 7, writes spaced by frames, and see which planes change.
   Decide: device depth over USB, or host stereo (`scancraft-stereo` / `scancraft-hybrid`
   already do VCSEL and Hybrid on the host, so host stereo is not new work).
   *Exit:* one decoded depth frame over USB with plane RMS on the table comparable to Wi-Fi
   (~0.2 mm). **2026-12-01:** device depth over USB confirmed (Full-field, 12.7 fps); accuracy 0.19 mm RMS
   on a cylinder (can) and 0.18 mm local RMS, flat target not measured; colour and Hybrid open.
2. **Link refactor + USB link logic** (no behaviour change). **Done 2026-12-01** (agent pool, no
   scanner). The seam of section 2 became two traits rather than one `Link`:
   - `ControlTransport` (`control.rs`): `cgi_once(query) -> Option<String>` (busy stays `Ok(None)`)
     and `download(path) -> Vec<u8>`. The reqwest code moved into `HttpControl`; `Control` wraps an
     `Arc<dyn ControlTransport>` and keeps every public method (`cgi`, `cgi_once`, `cgi_ok`,
     `download`, `preisp`, `set_stream_format`, `wait_for_output_fmt`, `turn_off_emitters`,
     `reboot`, transcript) with the same behaviour; `Control::new(ip)` still builds the HTTP one.
   - `MediaTransport` (`transport.rs`): `open_depth(spec, paused, first_packet, recorder, sink)`
     and `open_color(camera, sync, paused, recorder)`, both yielding whole `DecodedFrame`s and
     returning a `JoinHandle` the device aborts. `HttpMedia` keeps the Wi-Fi behaviour (reqwest
     stream, reconnect loop, `PacketParser`/`FrameDecoder` on a decode thread, `wire_record`
     recording, latest-slot hand-off, pause flag, first-frame notify). `RevopointDevice::new`
     takes control + media; `new_wifi` builds the HTTP ones. `color_stream`'s calibration download
     now goes through `Control::download` instead of reaching into `ctl.http` / `ctl.endpoints`.
   - `src/usb/` (platform independent): `XuChannel` (blocking `get`/`set` on the extension unit),
     `UsbShell` (run a command short or via `printf %s '…' >> <script>` pieces + `sh`, each long
     command in its own script named by a per-process nonce + counter so concurrent commands never
     clobber each other; reject NUL; read a file through selectors 1/2 with the 64 MB cap and
     always-close), `UsbControl` (a `ControlTransport` that runs, in one shell command,
     `rm -f <tmp> <out>; cd /vendor/usr/bin; REQUEST_METHOD=GET QUERY_STRING='<q>' ./zx_cmd.cgi
     > <tmp>; mv <tmp> <out>` so the answer file only appears once the CGI has finished, then polls
     every 50 ms up to 10 s; `'` in a query is escaped as `'\''`), and `usb::frames`
     (`depth_frame_from_uvc` for Y16 640×512 / 640×1024 / 1920×512; `uvc_y16_size` maps Full-field
     `DepthIrPair` 640×512 to 640×1024). A fake `XuChannel` emulates the device for the end-to-end
     tests. The Windows Media Foundation / KS code stays out of scope until phase 3.
3. **USB link + discovery.** **Done for Full-field HD 2026-12-03** (capture note above):
   - The connection's media source carries only the extension unit.
   - Each stream opens its own source from the symbolic link. A second reader on a used source
     delivered nothing.
   - A stop that finds the read waiting stops the stream's source.
   - Control queries go through a helper script on the device (~120 ms each).
   - Colour, VCSEL, Hybrid and the lasers over USB are still open.

   Original plan: `RevopointDriver::discover` also lists `2207:110C` devices
   (`DeviceTransport::Usb`, model from the serial's model code, as for Wi-Fi); `connect` builds
   the USB link; the first working mode is the one phase 1 proved (likely Full-field HD), then
   colour, then the rest of the table in `scan-modes.md`, each checked with `mode_check`.
4. **App.** A scripted app run over USB already works (2026-12-03, capture note §2.6: find,
   connect, preview, scan, save, exact replay; the "not implemented" error is gone). Still open:
   the device list looked at in a window, plug / unplug while the app runs, a scan with a moving
   scanner, and the findings of
   [the post-merge review](../reports/2026-12-03-usb-phase3-review.md). Release build: the MF/KS code is Windows-only (`cfg(windows)`);
   other platforms keep Wi-Fi.

## 4. Alternative to decide after phase 0
If the device kernel has a USB Ethernet gadget, a selector-7 command could switch the scanner
into USB network mode and the whole Wi-Fi driver would work over the cable (Revo's code knows
`192.168.3.99` as the "Ethernet" address). That changes the scanner's USB configuration at run
time, may hide the cameras until a reboot, and is a guess: only with the user's go-ahead, and
never persistently (nothing written under `/data`).

## 5. Rules for every USB test
- The scanner safety rules in `docs/HANDOFF.md` §3 apply unchanged: one client (Revo Scan
  closed, ScanCraft disconnected; the probe takes `scanner_lock`), never kill a streaming process,
  end streams by closing the reader.
- Never send POP 4 shell, HID, file-channel or `rk_preisp` commands to a `2207:110C` camera
  without verifying its `MI_00` `Y16 ` frame sizes and read-only XU selector 6 firmware string
  (`src/usb/identify.rs`); VID/PID alone also matches the Revopoint MetroX.
- Never SET XU selectors 4 or 5 (nor 17, the serial); no write through the file channel.
- HID: only Revo's `TRANS_CMD` command reports (no response flag, at most 60 characters, one at a
  time); nothing else is written to the HID interface and nothing is read from it (no probing).
- Register writes one at a time, with frames in between (`0x911` at least 6 frames apart).
- Do not leave blue / speckle mode with `0x3001 7`; expect a 40–45 s re-enumeration after any
  reset and re-find the device by serial, not by index.
- Recordings and dumps go to the data folder, never into the repository.

## 6. Open questions
Answered 2026-12-01: on-device depth over USB (yes, Y16 640×1024 in format 3); selector 7 (a
write-only root shell); mode messages reach the DSP over USB (yes, logged); frame rate (12.7 fps in
Full-field, faster than Wi-Fi's 6.5).

Still open:
- ~~Why the colour camera sends no frames~~: it streams next to a running depth stream
  (2026-12-04, capture note §3).
- ~~Hybrid 640×2560 with format 5 / display type 10 set first; Cross Lines 2560×1024~~: both work
  (2026-12-04/05). VCSEL: ~2.3 fps in its own layout over Y16 640×1024; a faster format is not
  known.
- Flat-target plane RMS over USB against Wi-Fi on the same target (a can gave 0.19 mm).
- Can the RGB and depth cameras stream at the same time? The scanner needs USB 3.1 or later
  (user, 2026-12-01; here on a USB4 port) and offers formats beyond USB 2.0's bandwidth, so it
  should.

## 7. Session switches, timing logs and start stages (2026-12-11)

For the test session of `eval/2026-12-11-research/session-plan.md` (outside the repo), driver side.
Defaults are unchanged; both switches are off unless set in the app's environment.

| Switch | Plan item | Effect |
| --- | --- | --- |
| `SCANCRAFT_USB_FIRST_FRAME_WAIT=<s>` | P4 | Until the first frame of a stream start the USB reader neither stops nor reopens a silent camera (default: reopen after 8 s); after `<s>` (at most 60) without a frame it opens the camera exactly once more and holds that source too until the start has given up (no second stop and reopen before the stop sequence); a source that opens after the deadline still gets 8 s. The start waits `max(20, <s> + 10)` s for the first frame (from the trigger mode); the reader gives up after `max(30, max(20, <s> + 10) + 8)` s. After the first frame the default watchdog applies. `usb/mod.rs::first_frame_wait`, `usb/windows.rs::Session` |
| `SCANCRAFT_LASER_RESTORE_RATE=1` | P5 | The stop sequence of a Cross Lines / Single Line stream sends `0x910` with the link's default laser frame time (USB 33000 µs) after `0x483` and the emitters and before `close_stream_all`. `device.rs::stop_extras` |

Logs added (P2): the `0x910` of every laser start and where it came from
(`laser frame time 0x910 33000 µs (USB default)` / `set by SCANCRAFT_LASER_FRAME_US`); the
`get_IMUStatus` time and reply or error at connect; the laser gain-map download error (it was
dropped silently); per USB stream start the time from the first open to the first frame, from the
source's open to it, the source number and the watchdog stops before it; `MFCreateDeviceSource`
and source reader + `SetCurrentMediaType` times (info on a reopen, debug otherwise); every HID
`WriteFile` and extension-unit GET / SET time at debug level, as a warning above 1 s; the time
from the trigger mode to the first frame. Button field: `docs/protocol/frame-header.md` §4.

Start stages (`scancraft_driver::StartStage`, logged as `start stage: ...` and handed to the
sink the app gives with `ScannerDriver::connect_with_progress` or `ScannerDevice::set_progress`),
in the order `device.rs` runs them: connect: Connecting (USB / Wi-Fi), ReadingCalibration,
CheckingImu, Connected; start: StoppingPreviousStream (only when one runs), SwitchingMode (with
`reload` when the stream format differs from the one this connection selected last: the DSP
reloads, ~6 s over USB), OpeningStream, WaitingForFirstFrame, ReopeningStream (a reopen before the
first frame), SettingUp ("the lasers", "the projector", ...), StartingColor, Ready; stop: Stopping,
Stopped. `StartStage::text()` is the user's status line.

App side (`apps/scancraft/src/stream_status.rs`, `app.rs`):

- **`SCANCRAFT_NO_AUTO_PREVIEW=1`** (P3, off unless 1 / true / yes / on): after a capture stops
  the app does not start the live preview on its own (the Full-field preview round trip, two DSP
  reloads, before the next Continue). Connecting still starts the preview; Live Preview still works.
- **Timing logs** (P2, app half), each with the ms since the click: `click: Starting the capture
  (<mode> · <tracking> · <object>; live preview on|off)` / `click: Continuing <pass>` / `click: Stop
  Capture`, `<op>: got the scanner N ms after the click (waited M ms for it)` (the start task holds
  the device lock), every step shown to the user (`<op>: <step> (N ms after the click)`),
  `start_scan returned after N ms with the scanner`, `<op>: capture running (first frame in) N ms
  after the click`; the live preview's start / stop asks and `live preview: stopped N ms after the
  stop was asked (waited M ms for the scanner)`.
- **Status while a stream starts:** the driver's stages go through the progress sink to a channel;
  the view shows the current step with a spinner and the seconds since the click
  (`kit::viewport_progress`): "Starting the capture · Switching the scanner to Cross Lines (the
  scanner reloads, about 6 s)… · 4 s". Before the start task holds the scanner the app's own step
  shows ("Stopping the preview" when a preview ran, else "Waiting until the scanner is free"),
  then "Starting the scanner"; driver stages reported before that belong to the operation still
  running and are not shown.
- **Scanner buttons:** each `ScannerKey` is logged (`scanner button: Play down (code 0x72, field
  .., key time .. ms, device .. ms)`). Since 2026-12-11 a press acts (`scanner_buttons.rs`): Play
  starts / stops a capture, + / − step the chosen setting (exposure, gain or laser exposure; over
  USB never sent during a stream, applied at the next start), M picks the setting;
  `docs/protocol/frame-header.md` §4.
