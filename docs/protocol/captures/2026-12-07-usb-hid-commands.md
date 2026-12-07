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
- The USB rule (`2026-12-04-usb-modes.md` §6a) is unchanged: no control traffic during a stream
  beyond the start and stop sequences, whatever the route.
