# Scanner-side tools for the button / start-delay / 100 fps session (2026-12-11)

Three POP 4 tools and one offline tool, written for the test session on the scanner buttons, the
Continue delay and the 100 fps hang (session plan items P6-P8; the plan itself is outside the
repo). **They have not been run against a scanner yet.** They compile with
`cargo build --examples -p scancraft-driver-revopoint`; the offline tool was checked on two
recordings from 2026-12-11.

## Rules (HANDOFF §3, all apply)

- Run the scanner tools **only with ScanCraft and Revo Scan closed and the scanner idle**. Each
  tool refuses while `scancraft.exe`, `3DGSScene.exe` or `RevoScan6.exe` runs (a connected app
  that has been idle for over 20 minutes holds a lock old enough to be taken over as stale), and
  then takes the scanner lock. No tool starts a stream or sends a DSP message.
- Commands go to the scanner as HID `TRANS_CMD` reports, as Revo Scan sends them; the tools
  refuse when the HID interface cannot be opened and with `SCANCRAFT_USB_COMMANDS=xu`.
- Every command is either one block (under 60 characters) or a script written to `/tmp` and run
  only after it reads back exactly as written (the device runs blocks asynchronously).
- Nothing is written outside `/tmp` (RAM disk) and `/data/scdiag`; nothing is restarted or
  killed. Output that could hold a serial is redacted to the placeholder.

## `usb_shell_ro` — key path and IMU query, read-only (P6, Block C)

```
cargo run --release -p scancraft-driver-revopoint --example usb_shell_ro -- keys
cargo run --release -p scancraft-driver-revopoint --example usb_shell_ro -- evdev <N> 16
cargo run --release -p scancraft-driver-revopoint --example usb_shell_ro -- evget
cargo run --release -p scancraft-driver-revopoint --example usb_shell_ro -- imu 5
```

- `keys` — `/proc/bus/input/devices`, `ls -l /dev/input`, the `/sys/class/input` names and key
  capabilities, which processes hold an event device open, the input/key/adc/gpio lines of
  `dmesg` (no `-c`), `linux,code` entries of the device tree. Expected: an adc-keys / gpio-keys
  device with codes 114 / 115 / 139 / 158 held by `zxmain` (Revo's codes 0x72 / 0x73 / 0x8B /
  0x9E would then be Linux key codes).
- `evdev N C` — starts one detached `dd` (`</dev/null >/dev/null 2>/tmp/ev.dd &`) that copies C
  events of `/dev/input/eventN` to `/tmp/ev.bin` and then ends by itself. Refused if the device
  does not exist or an earlier one still runs. Press Play, +, −, M slowly after starting it. If
  fewer than C events come, the `dd` waits until the next reboot (harmless, it is not killed):
  **start no stream before that reboot**.
- `evget` — reads `/tmp/ev.bin` and decodes it in the 64-bit (24-byte) and 32-bit (16-byte)
  `input_event` layouts, naming the key codes and down / up / repeat. An empty file while the `dd`
  runs means `zxmain` grabs the device (rely on the frame headers instead).
- `imu [count]` — times `cam_type=imu&get_IMUStatus` (the connect query that hit the 10 s USB CGI
  timeout at 4 of 20 connects), up to 5 times 3 s apart.

## `usb_scdiag` — post-mortem logger (P7, Block C4 / E)

```
cargo run --release -p scancraft-driver-revopoint --example usb_scdiag -- start
cargo run --release -p scancraft-driver-revopoint --example usb_scdiag -- status
cargo run --release -p scancraft-driver-revopoint --example usb_scdiag -- stop
cargo run --release -p scancraft-driver-revopoint --example usb_scdiag -- get E:\Claude\eval\<dir> [--tail 512]
cargo run --release -p scancraft-driver-revopoint --example usb_scdiag -- delete
```

`start` checks that `/data` has at least 32 MB free and that `usb_dsplog`'s filter is not running
(it empties the kernel log with `dmesg -c`), then starts a loop at `nice 19` on the scanner. Every
3 s it appends to `/data/scdiag/diag.log`, which survives a power cycle:

| Prefix | Content |
| --- | --- |
| `@@` | time, uptime, `/proc/loadavg` |
| `K` | kernel-log lines newer than the last look (plain `dmesg`, compared by time stamp; the DSP's per-frame lines left out; at most 400 per look) |
| `T` | `name pid tid comm state wchan` of every `zxmain` and `rkaiq_3A_server` thread: all every 60 s, only the changed ones in between |
| `Z` | the new end of `/tmp/webroot/zxmain.log` (at most 4 KB per look) |

`sync` every 15 s; the log rotates at 2 MB into `diag.log.1` (about 4 MB at most); the loop stops
by itself after 2 h, below 8 MB free, or when `stop` removes its run flag (it is never killed). Its
script and its run flag live in `/tmp`, so neither comes back after a reboot (the power cycle of a
hang leaves no flag behind that would block `delete` or the next `start`). The loop may run while the app
scans (it sends nothing over USB); only the tool's own calls need the idle scanner.

After a hang (Block E): Stop / Disconnect, close ScanCraft, power cycle, then `get` (copies the
logs to the PC, serials redacted), read them, `delete`. At the end of the block: `stop`, `get`,
`delete`.

## `frame_header_keys` — offline header scan (P8)

```
cargo run --release -p scancraft-driver-revopoint --example frame_header_keys -- <pass>\raw.bin [--stats] [--all]
```

Reads a recording (either form, through `scancraft_driver::recording`), finds the in-band `abcd`
header in every stream format — the start of the frame for stored USB packets and QuickLZ (Wi-Fi)
packets, after the JPEG end marker for JPEG packets — and prints one line per change of header
bytes 8..15 with `dev_ms` (u32 at byte 20), in the shape of the driver's live `scanner key:` line,
so the live log and the recording can be compared. Bytes 16..19 are printed but not compared
(pixel-like in Cross Lines frames). `--stats` adds per-byte statistics of bytes 4..27.

On the 2026-12-11 recordings: Full-field (853 frames) has `b8=0x9e b12..15=61 70 d5 bd` in every
frame; the laser pass of that day (2996 frames, YUY2) has zeros in bytes 8..15. A Python
copy for the research folder (`scan_hdr_all.py`, no QuickLZ decoding) gives the same result.
