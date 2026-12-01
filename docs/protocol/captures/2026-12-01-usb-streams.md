# POP 4 over USB: streams and the command channel (2026-12-01)

Phase 1 of `docs/architecture/usb-transport.md`. Tool: `examples/usb_probe.rs` modes `stream`,
`selectors`, `cmd` (Windows 11, inbox drivers, USB4 port, firmware v5.3.99.20261010). Frames went to
`%TEMP%\scancraft-usb-probe` (58 MB, outside the repo). Scene: desk with a laptop, a can and a bottle
about 0.5–0.8 m away; nothing placed in the 250–500 mm working range.

## 1. Selector 7 is a root shell [C]
`usb_probe cmd "echo usbtest > /tmp/usbtest.txt" --read /tmp/usbtest.txt` returned `usbtest` through
the file channel. Selector 7 takes one NUL-padded ASCII command of at most 59 bytes and returns nothing
itself (a GET afterwards reads zeros); output goes to a file and back through selectors 1/2, the same
pattern as `system_cmd` + `download` over Wi-Fi (device-internals.md §1). Longer commands: the probe
writes them to `/tmp/.usbcmd.sh` in pieces (`printf %s '…' >> …`) and runs `sh` on it.

**The Wi-Fi control API works over USB:** the scanner has no `wget`/`curl`, but its CGI is a plain
program. `cd /vendor/usr/bin; REQUEST_METHOD=GET QUERY_STRING='<query>' ./zx_cmd.cgi > /tmp/q.txt`
answers exactly as over HTTP, e.g. `cam_type=mipi&get_depth_output_fmt` → `{"result":2}`,
`set_display_reso…` → `{"result":0}`, `set_depth_output_fmt=3` → `{"result":0}` and then
`{"result":3}`. So every query in `control.rs` has a USB form; no new protocol is needed.

The same processes run as over Wi-Fi (`ps`: `/tmp/zxmain`, `lighttpd`, `rkaiq_3A_server`,
`dropbear`), and the DSP log (`dmesg`) shows each `rk_preisp` message, as in device-internals.md §2.

## 2. Depth formats = the scanner's display types [C]
`get_display_reso` over USB lists the device's frame layouts; the UVC Y16 sizes are those layouts
with 2 bytes per pixel counted as two Y16 pixels' worth of bytes:

| UVC type (`info` index) | Y16 size | Device layout (`get_display_reso`) | Content | Rate seen |
| --- | --- | --- | --- | --- |
| 14 | 640×512 | `depth` 640x512x2 | z16 only | 7.9 fps (fmt 2, nothing sent) |
| 17 | 640×1024 | `depth+ir` 640x512x4 | z16 ‖ IR-L ‖ IR-R (8 bit), the Wi-Fi Full-field layout | 7.8–8.8 fps untouched; **12.4–12.7 fps** in fmt 3 with the Full-field setup |
| 23 | 1920×512 | `depth+ir+p` 640x512x6 | z16 ‖ four 8-bit 640×512 IR images (two per camera) | 4.0 fps |
| 20 | 640×2560 | `depth+st+sp` 640x512x10 (Hybrid) | 2 frames, then silence (fmt 2 active) | — |
| 26 | 2560×1024 | `depth+sp+ls` 1280x1024x4 (Cross Lines) | not tried | — |

Byte layout of type 17 (1 310 720 bytes): 655 360 bytes little-endian z16 (0.01 mm units, as Wi-Fi),
then 327 680 bytes IR left, 327 680 bytes IR right, each 640×512 row-major. In type 23 each 8-bit image
is 640×512 row-major too (seen as 1280-byte rows, they show even rows left, odd rows right).

The first `ReadSample` returns an empty "stream tick" sample (flag `0x100`); frames follow after
0.07–4.2 s (4 s when the format was not already set).

## 3. Full-field HD depth over USB [C]
Revo's start order from device-internals.md §3, all over USB:
1. CGI `close_stream_all`; `cam_type=mipi&set_display_reso=1&&set_display_width=640&&set_display_height=512&&set_display_type=4`;
   `cam_type=mipi&set_depth_output_fmt=3` (then `get_depth_output_fmt` = 3);
2. open UVC type 17;
3. at frame 1 CGI `cam_type=mipi&set_trigger_mode=0`;
4. from frame 3, one message per frame: `0x488 0`, `0xb11 11000`, `0x911 3000`, `0x903 0x10`,
   `0xb07 0`, `0x910 7000`, `0x707 <z range>`, `0x705 10`, (`0xa04 0`), `0xb03 0`, `0xb04 1`.

The DSP logged every message (`id_msg_algo_set_z_range range[250 - 500]`, `…background threshold :10`,
`id_msg_ld_enable_type_t`, `cam(0) unknown msg(0xa04)` as on Wi-Fi) and `rv_projector_trigger end`
every ~159 ms. The IR images became rectified (warped borders), as in the Wi-Fi fmt 3 stream.

- With `0x707 250 500`: depth empty, because nothing in the scene was closer than 500 mm.
- With `0x707 200 1500`: **real depth** from frame ~14 on: the can and the bottle label at a median
  of 539 mm (4 % of pixels; the rest is a black laptop screen or out of range). 12.66 fps steady.

Without format 3 (format 2 as left after plug-in, or after only opening the camera), the same messages
reach the DSP but no depth comes out. Opening a UVC type does not select the output format.

Closing the stream makes the device send `0x483` (stop trigger) itself (DSP log). The test ended with
`0xb04 0`.

## 4. Not working yet
- **Colour camera:** no frame at MJPG 30 fps, NV12 30 fps or MJPG 10 fps, also after Revo's colour
  setup (`cam_type=usb&set_resolution=1&width=1280&height=1024`, `set_aa_mode=1`, `set_aeMaxExp=9`,
  `set_whitebalance_mode=1`, all answered). Untested: with a depth stream running at the same time.
- **Y16 640×2560 (Hybrid):** two frames, then nothing, while the device was in format 2 (the Wi-Fi
  Hybrid hang had the same look when the format / display type order was wrong). Untested with
  format 5 and display type 10 set first.

## 5. Accuracy over USB [C]
Full-field HD with the General preset (`0x707 250 500`), `tools/usb/full_field.sh`, 45 frames at
12.4 fps; the scene was a spray can and a bottle about 267 mm away (no flat target), frames 20–44.

| Measure (`tools/usb/`) | Result | Compare |
| --- | --- | --- |
| `cylinder_fit.py` on the can (columns 270–410, 58 000 px per frame) | **RMS 0.19 mm** (0.182–0.19 per frame), diameter 66.65 mm (66.64–66.69 over 25 frames), axis tilt 3.2° | Wi-Fi table plane 0.205 mm (2026-11-01) |
| `plane_rms.py` local RMS (16×16 px cells) | 0.177 mm median | Wi-Fi same method ~0.2 mm |
| `plane_rms.py` whole-plane RMS | 0.52 mm: **not a valid figure here**, the "plane" is a strip down the curved can | — |

So depth over USB is as good as over Wi-Fi on this evidence, at twice the frame rate. Not checked:
the can's real diameter (a caliper reading would check the scale), a flat target, other presets.

## 6. Probe problems found and fixed
- A `ReadSample` blocked on a silent device does not return after `IMFMediaSource::Shutdown`; the first
  version then waited for it forever (the 640×2560 run; ended with `Stop-Process` with the user's
  go-ahead; the scanner kept working). The probe now leaves such a thread to process exit and releases
  the scanner lock first.
- A crash (stack overflow in the long-command helper, fixed) leaves the lock file behind; it names the
  dead process and had to be deleted by hand.
- Git Bash rewrites arguments that start with `/` into Windows paths: run the probe with
  `MSYS_NO_PATHCONV=1` (or from PowerShell) when passing device paths.
