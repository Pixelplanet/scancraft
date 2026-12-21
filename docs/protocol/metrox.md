# Revopoint MetroX over USB: protocol notes

MetroX protocol work contributed by Sirgio Labs from Sirgio Datum
(github.com/King1704G/sirgio-datum), under ScanCraft's MIT OR Apache-2.0. Everything here was
observed on the owner's MetroX under Linux with libusb, from the device's standard USB descriptors
and our own recordings (2026-12-03..14); no vendor code was used. The driver is
`crates/scancraft-driver-metrox`. Tags: [C] confirmed, [I] inferred.

## 1. Device and interfaces [C]

- VID:PID `2207:110C` (Rockchip), the same pair as the POP 4. The firmware's USB gadget script
  sets manufacturer "Chishine3d" and product "REVO_PRODUCT", and names the two UVC functions
  "DepthCam" and "RGBCam".
- Needs SuperSpeed. On some AMD boards the chipset's USB-C ports stall; a CPU-attached port works.
  A scanner left powered through a host reboot can hang until it is replugged.

| If | Class | Endpoints | Use |
| --- | --- | --- | --- |
| 0 | VideoControl "DepthCam" | interrupt IN `0x81` (16 B, UVC status) | depth controls |
| 1 | VideoStreaming | isochronous IN `0x82`, 30720 B per interval (1024 x burst 10 x mult 3) | depth / IR, Y16 modes 1-6 (YUYV formats also listed) |
| 2 | VideoControl "RGBCam" | interrupt IN `0x83` | colour camera controls |
| 3 | VideoStreaming | isochronous IN `0x84` | colour, MJPEG 1600x1200 (works through plain V4L2) |
| 4 | HID, 1024-byte reports | interrupt IN `0x85`, OUT `0x01` | vendor command channel (not used) |

Units on interface 0: camera terminal 1, processing unit 2, extension unit 4 with GUID
`c2211a6d-787e-3c4a-ac06-7e434b676f9a` (the POP 4's extension unit has the same GUID).

## 2. Telling a MetroX from a POP 4 [I until checked on hardware]

Both enumerate as `2207:110C` / "REVO_PRODUCT". The driver reads the Y16 frame sizes from
interface 1's class-specific descriptors: a MetroX offers 800x600 and 1600x1200 (section 4), a POP 4
offers 640x512, 640x1024, 640x2560, 1920x512 and 2560x1024 (`docs/architecture/usb-transport.md`).
The MetroX sizes come from Sirgio Datum's mode table, which was read from these descriptors;
the descriptor bytes themselves were not saved, so the parser is tested on synthesised ones.

Note for Windows: `RevopointDriver::discover` lists every `2207:110C` camera as a POP 4
(`src/driver.rs`, `usb_devices`), so a MetroX would show up there too.

## 3. Streaming [C]

- UVC 1.0 probe/commit (26 bytes): `bmHint` 1, `bFormatIndex` 2 (Y16), `bFrameIndex` = mode,
  `dwFrameInterval` 2,000,000 (5 fps). Then `SET_INTERFACE(1, alt 1)`.
- No vendor "enable" command. The first frame arrives 7-9 s after the alternate setting.
- Payload headers are 2 bytes: no PTS/SCR. FID toggles per frame and EOF ends it, as in UVC.
- With the kernel's `uvcvideo` on some xHCI controllers every isochronous TD of this endpoint
  fails ("Event dma ... not part of TD") and no frame is delivered. Through libusb the ring is the
  application's: when no transfer completes for 80 ms, cancelling and resubmitting every transfer
  recovers it (`metrox_cap.c`, `src/usb.rs`).
- Stop: cancel the transfers, wait for them, `SET_INTERFACE(1, alt 0)`.

## 4. Stream modes [C]

| Mode | Y16 frame | Depth | IR pairs | Content |
| --- | --- | --- | --- | --- |
| 1 | 800x600 | 800x600 | 0 | dense depth (interpolated between projector lines) |
| 2 | 800x1200 | 800x600 | 1 | striped depth + one IR pair |
| 3 | 800x1800 | 800x600 | 2 | striped depth + two IR pairs |
| 4 | 1600x1200 | 1600x1200 | 0 | measured projector stripes only (~31 % of pixels) |
| 5 | 1600x2400 | 1600x1200 | 1 | striped depth + one IR pair |
| 6 | 1600x3600 | 1600x1200 | 2 | striped depth + two IR pairs |

For a depth image of H x W the frame bytes are:

```text
[ depth u16 H*W | pair 1: left u8 H*W, right u8 H*W | pair 2 (modes 3, 6): left u8 H*W, right u8 H*W ]
```

The extra Y16 rows are a container for packed 8-bit planes. In the two-pair modes pair 1 is darker
with black borders (looks rectified), pair 2 brighter with the full field of view (looks raw); the
single pair of modes 2/5 looks like pair 2. The IR images show the scene under flood light, no
pattern. [I] Which image is which physical camera, and whether pair 1 is the rectified input of the
depth, is not verified. The driver uses mode 1 and puts pair 1 into `SensorFrame::ir` with
`rectified: false` in the stacked modes.

## 5. Frame header [C]

Every frame (all modes) starts with 16 bytes that overwrite the first 8 depth pixels:

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 4 | magic `"abcd"` |
| 4 | u32 LE | tag |
| 8 | u8 | key code (Linux input codes: Play 114, + 115, M 158, - 139) |
| 9 | u8 | key level (1 = pressed, 0 = released) |
| 10 | 2 | unused (0 in the recordings checked) |
| 12 | u32 LE | key time, ms |

- The buttons appear only here: the UVC status endpoint `0x81` and the HID IN endpoint `0x85` stayed
  silent during presses (key codes mapped by recording while the owner pressed each).
- The tag is neither a counter nor a clock: in the recordings consecutive frames carry unrelated
  values, and some values repeat. There is no device time base, so the driver stamps frames with
  host time when they complete.
- Without zeroing, the magic reads as depth: "ab" = 25185 = 251.85 mm, inside the working range.
  The driver zeroes those 8 pixels.

## 6. Frame pairs [C]

Each sensor exposure arrives as two consecutive frames ~40 ms apart (identical IR, nearly identical
depth), then ~330 ms until the next pair: about 2.7 real exposures per second at the nominal 5 fps.
In a 667-frame hand-held recording the frame gaps were 333 short and 333 long (5th / 50th / 95th
percentile 0.04 / 0.18 / 0.33 s). A UVC SET sent right after a pair shows up one pair later
(~0.4 s). The driver records both frames and sends the first of each pair to the app
(`PAIR_WINDOW_MS` = 150).

## 7. Depth unit and camera model [C]

- Depth is little-endian `u16`, 0 = no measurement. The unit comes from extension unit selector 14,
  which answers vendor property queries: SET the property id `0x918` (bytes `0x18 0x09`, padded to
  `GET_LEN`), then GET returns 100, i.e. 1/100 mm.
- The depth map lives in the **rectified left camera** of the stereo pair: unproject pixel (u, v)
  with `pL` from `camparam.yaml` scaled to the frame size (800x600 = half), no lens distortion,
  depth = z along the rectified optical axis. `pL`'s principal point lies far below the image
  centre (vertical stereo baseline).
- `cameraMatrixL` is the raw left camera. Its focal length is nearly the same, but its principal
  point is ~490 px away, which shears every cloud by about 0.24 z. Measured on a lithographic
  dot board (20.000 mm pitch, 17 x 10 dots, 346 frames, ~5,500 neighbour pairs, board at
  209-325 mm, tilts up to 16 deg): `pL` gives +731 ppm spacing error and no shear (-0.007);
  `cameraMatrixL` gives +4,915 ppm and a shear of +0.171; adding `distCoeffL` makes it worse.
  The driver never falls back to `cameraMatrixL`.
- The remaining +0.07 % is a uniform depth scale that held up on held-out frames for one device;
  the driver does not apply it [I: per device, would need a per-device refinement file].
- Axes: the map is in OpenCV convention (x right, y down, z forward). `DepthMap::to_point_cloud`
  turns it into ScanCraft's scanner frame (+X right, +Y forward, +Z up), so the driver passes the
  `pL` intrinsics unchanged (`tests/spec_frame.rs`, `decoded_depth_back_projects_into_scancraft_axes`).

## 8. Calibration file channel [C]

Extension unit 4 has a read-only file channel:

1. SET_CUR selector 1 with `{0x01, path, zero padding}` (60 bytes = `GET_LEN` of selector 1) opens a file.
2. Each GET_CUR on selector 2 returns `{u32 n, n <= 56 data bytes}`; `n == 0` ends the file.
3. SET_CUR selector 1 with zeros closes it (the driver always closes, also after an error).

The calibration lives in `/data/camparam/`: `camparam.yaml` (OpenCV `FileStorage` YAML:
`cameraMatrixL/R`, `distCoeffL/R`, stereo rotation and translation, `pL`, `pR`, `Q`, `deviceID`,
`width`/`height` 1600x1200) and binary tables (`LC_RT.bin`, `Distort.bin`, `Pl.bin`, `Prgb.bin`,
`mapparamL.bin`, `mapparamR.bin`, `metroExtra.bin`). A read was byte-identical to an earlier copy.
The files are per device: the driver reads `camparam.yaml` at connect and keeps it only in memory
and in the pass's capture record. They are never committed or shipped.

## 9. Exposure and gain [C]

Standard UVC controls on interface 0; the firmware maps them onto the IR sensors (its own log
showed a UVC GET being served from sensor registers). No vendor command is needed.

| Control | Request target | Size | Range reported | Power-on |
| --- | --- | --- | --- | --- |
| Auto-exposure mode | CT (unit 1) selector 2 | 1 | GET_DEF 2; 1 = manual | 1 |
| Exposure time | CT selector 4 | 4 | see the GET_MAX = 0 quirk below | 5007 |
| Gain | PU (unit 2) selector 4 | 2 | 1..15, res 1 | 1 |

- **GET_MAX = 0 quirk:** firmware v2.2.02 answers GET_MAX = 0 for the exposure time (GET_MIN = 1,
  GET_CUR = 5007, GET_RES = 100) - a reported range of 1..=0 would refuse every value. The driver
  detects the impossible range (min > max) and falls back to the measured working range
  1..=15000 us (`ControlRange::sanitized` in `src/link.rs`, with a warning log); the gain range is
  reported correctly. The 1..15000 us in older notes is that working range, not what GET_MAX
  answers.
- The sensor rounds exposure to its line time (15000 reads back as 15011). GET_DEF is not
  meaningful (32 / 0); the real power-on values are 5007 us and gain 1.
- Values persist until power-off and survive stream start/stop. While streaming, GET_CUR right
  after a SET returns the previous value; the new one applies at the next exposure cycle.
- Measured in mode 1 on a white plaster bust on a black matte disc at ~240-280 mm, valid pixels:
  the default 5007 us / gain 1 gives the bust 96 % and the black disc 0.7 %; 15000 us / gain 8
  gives the disc ~19 % while the white bust drops to 7 % (saturated). Exposure alone barely helps;
  gain together with a long exposure does. There is no single setting for a black-and-white scene.
  ScanCraft's presets: General = 5007 us / 1, Dark = 15000 us / 8.
- The driver sets values only inside the range the device reports and restores the values it
  found at connect when it disconnects.

## 10. Not used, and why [C]

- **Projector / laser control.** No standard control maps to it. The vendor software and
  Jason8-'s Revopoint-MetroX-Linux-Utility (MIT) drive the emitters with shell lines that write
  registers of the on-board vision processor (`echo s <reg> <args> > /dev/rk_preisp*`), sent over
  the HID channel (magic `0x5a5a5a5a`, command `0x0101`) or an extension-unit "execute" selector -
  the same family of commands as the POP 4's (`docs/protocol/device-internals.md`). That is
  arbitrary shell execution with undocumented safe ranges, so this driver does not send it: the
  laser-line modes are `NotImplemented`. The lasers are Class 2M.
- **Other extension-unit selectors.** The POP 4 notes say a SET on selectors 4 or 5 disconnects the
  device; the driver SETs only selectors 1 (file open/close) and 14 (property id) and GETs 2, 6, 14.
- **Auto exposure.** Advertised (GET_DEF 2), never tried.
- **Colour camera.** MJPEG on interface 3 streams through V4L2; this driver does not read it yet.

## 11. Windows [I]

Not tested on Windows. Static evidence from Revo Metro 5.8.8 (the vendor app, Windows):

- The installer ships no driver package: no `.inf`, `.sys`, `.cat`, libusb, WinUSB or UsbDk files
  (only `AdbWinUsbApi.dll`, which belongs to the bundled `adb`).
- Its `3DCamera.dll` imports `MFPlat.DLL` (`MFCreateDeviceSource`,
  `MFCreateSourceReaderFromMediaSource`, `IMFSourceReaderCallback`) and reads extension-unit data
  with `KsProperty` (strings "getXuData", "PROPERTY_EXT_DEPTH_SCALE", and a source path ending in
  `usb\mediaFundationWindows\sensor-windows.cpp`) - the same SDK layout Revo Scan uses for the POP 4.

So the MetroX most likely runs on Windows' inbox UVC driver (`usbvideo.sys`), as the POP 4 does,
and a Windows link should do what ScanCraft's POP 4 link does (`crates/scancraft-driver-revopoint/
src/usb/windows.rs`): `IMFSourceReader` on the DepthCam function at Y16, `IKsControl::KsProperty`
on extension unit 4 for selectors 1/2/14, and the camera-terminal / processing-unit controls for
exposure and gain. Replacing the driver with WinUSB (Zadig) would let libusb in but would take the
interface away from `usbvideo`, and Revo Metro would stop seeing the scanner. Unverified: that Media
Foundation lists the 800x600 Y16 type (it lists the POP 4's Y16 types).
