# POP 4 over USB: plan (2026-12-01)

Status: **phase 0 done (go)**: the read-only probe found both cameras, the extension unit and
the file channel on Windows' own drivers, and read the calibration over USB
(`docs/protocol/captures/2026-12-01-usb-probe.md`). No streaming yet. ScanCraft finds the POP 4 only over the network today
(`discovery.rs`, UDP `{intent:0}` to port 8080); `RevopointDriver::connect` refuses
`DeviceTransport::Usb` (`driver.rs:46`). A scanner plugged in by USB is therefore never listed.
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
  `0x01`, IN `0x83`). The HID channel answered nothing they tried.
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
- Y16 640×2560 = ten 320×512 images (right camera 0–4, left 5–9; 0–3 / 5–8 fringes, 4 / 9
  speckle). All3DScan computes depth **on the host** (census + SGM on images 4 and 9). Whether the
  device can also deliver its own depth over USB, as `fmt 3 / type 4` does over Wi-Fi, is not
  known.
- Pitfalls: two `0x911` writes with no frame in between stop the stream (keep 6 frames apart);
  `0xb04 1` only takes effect about five frames after stream start; open/start can "succeed" on a
  dying device (wait for a first frame); leaving blue/speckle mode or a USB reset re-enumerates
  the device (40–45 s); the XU can be missing for a few seconds after plug-in.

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

What does not carry over 1:1 and needs its own answer:
- The CGI's `system_cmd` returns output; selector 7 may be write-only [I]. If so, reads (e.g.
  `get_sn`, `wait_for_output_fmt`) go `cmd > /tmp/x` then the file channel reads `/tmp/x` [I,
  to test].
- Stream format: over Wi-Fi `set_stream_format` picks `output_fmt` / display type and the frame
  arrives in our framing; over USB the UVC media type is chosen by the host. Which Y16 size
  matches which device format, and whether `output_fmt 3` (on-device depth) exists over USB, is
  the main unknown (phase 1).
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
   (~0.2 mm).
2. **Link refactor** (no behaviour change): introduce `Link`, move the Wi-Fi code behind it,
   all driver tests and `mode_check` unchanged. Can run on the agent pool (no scanner needed).
3. **USB link + discovery.** `RevopointDriver::discover` also lists `2207:110C` devices
   (`DeviceTransport::Usb`, model from the serial's model code, as for Wi-Fi); `connect` builds
   the USB link; the first working mode is the one phase 1 proved (likely Full-field HD), then
   colour, then the rest of the table in `scan-modes.md`, each checked with `mode_check`.
4. **App.** Transport shown in the device list; plug / unplug while the app runs; the
   "not implemented" error goes. Release build: the MF/KS code is Windows-only (`cfg(windows)`);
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
- Never SET XU selectors 4 or 5; no HID fuzzing; no write through the file channel.
- Register writes one at a time, with frames in between (`0x911` at least 6 frames apart).
- Do not leave blue / speckle mode with `0x3001 7`; expect a 40–45 s re-enumeration after any
  reset and re-find the device by serial, not by index.
- Recordings and dumps go to the data folder, never into the repository.

## 6. Open questions
- Does the POP 4 deliver on-device depth over USB (some Y16 size = z16 + IR)?
- Is selector 7 write-only, and does it accept `system_cmd`-style shell commands or only the
  `rk_preisp` form?
- Does the depth camera honour the same mode registers (`0x3001`, `0xb04`, `0x707`, ...) when
  streaming over UVC, and are the frame rates (1.5–7.4 fps reported) good enough for handheld use?
- Can the RGB and depth cameras stream at the same time? The scanner needs USB 3.1 or later
  (user, 2026-12-01; here on a USB4 port) and offers formats beyond USB 2.0's bandwidth, so it
  should; to be measured in phase 1.
