# POP 4 Wi-Fi modes: own access point or join a network (2026-12-06)

How the scanner decides between broadcasting its own Wi-Fi (access point, "host") and joining an
existing network (station, "client"), and how Revo Scan changes it. Open item: `open-issues.md`
§4.8. Tags: [C] confirmed on our scanner or in Revo's files, [I] inferred, [H] hypothesis.

Sources: the scanner's boot script `/vendor/usr/bin/zx_start.sh` and its config files, read over
USB with `crates/scancraft-driver-revopoint/examples/usb_netinfo.rs` (read-only, redacts network
names, passphrases, MACs, serials); Revo Scan 6's `3DCamera.dll` (file version 3.2.427.0) strings;
Revo's `sdk.log` (`%LOCALAPPDATA%\Revopoint\RevoScan6\logs`). Firmware v5.3.99.20261010. One
live switch on 2026-12-06 (§3.1).

## 1. Two independent switches, read once at boot [C]

Step 3 of `zx_start.sh` runs `start_wifi_station &` and `start_wifi_hostapd &` side by side.
Each one reads a flag line `#OnOff=enable|disable` (case-insensitive, `#` optional) in its own
config file:

| Mode | Config file | Flag | When on, the script runs | Missing / bad flag |
| --- | --- | --- | --- | --- |
| Station (join a network) | `/data/wpa_supplicant.config` | `#OnOff=enable` | `wpa_supplicant -B -i wlan0 -c /data/wpa_supplicant.config`, then `udhcpc -b -i wlan0` (address by DHCP) | off |
| Access point | `/data/hostapd.conf` | `#OnOff=enable` | `ifconfig wlan1 192.168.179.1`, `hostapd -B /data/hostapd.conf`, `udhcpd` (hands out addresses), `wl scansuppress 1` | **on** |

So both can be on at once (station on `wlan0`, AP on `wlan1`, one radio `phy0`), and the flags
only take effect at the next boot: nothing in the script re-reads them later. `/data` is a link to
`/userdata` (persistent).

- If a file is missing, it is copied from the factory default in `/vendor/usr/etc/` first.
  Factory defaults: `hostapd.conf` `#OnOff=enable` (AP on, open: `wpa=0`, SSID
  `POP4-REVO-<first 8 characters of the serial>`, 5 GHz, `channel=0` = automatic),
  `wpa_supplicant.config` `#OnOff=disable`.
- If `hostapd` fails to start, the script copies the factory `hostapd.conf` over `/data`'s and
  starts it again: a broken AP config falls back to the open factory AP [C, script].
- The AP's SSID is rewritten to match the serial when the serial changed (`check_hostapd_conf`).
- `/etc/init.d/S21appinit stop` kills `hostapd` and `udhcpd` but not `wpa_supplicant`.

Our scanner before the test: `hostapd.conf` `#OnOff=disable`, `wpa_supplicant.config`
`#OnOff=enable` with one network (WPA2/WPA3 PSK) [C].

**USB takes Wi-Fi down** [C, `/tmp/webroot/zxmain.log` after a boot with the USB data link
plugged in]: `zxmain` watches USB plug/unplug events, and 4.8 s after boot, once the UVC link is
up, logs `set_wlan_onoff … is uvc connect, pop4 set wlan down`. The boot script had already
configured the AP (`get wlan1 ip is 192.168.179.1`, `udhcpd` running), but neither `hostapd` nor
`wpa_supplicant` was left running and both interfaces were down. So "the scanner is on Wi-Fi or
USB, never both" is the firmware's own rule, and a Wi-Fi mode can only be checked with the USB
data link unplugged (power from a charger or power bank).

## 2. What Revo Scan does [C strings / I flow]

`3DCamera.dll` (`cs::Camera`):

| Function | What it touches | Evidence (string offset in the DLL) |
| --- | --- | --- |
| `getApNetworkingInfo` | reads `/data/hostapd.conf` (`getUserData`), reports SSID and whether a password is set (`wpa=0` → none) | `0x32e3ea8`; logged in `sdk.log` on every USB connect |
| `setApNetworkingInfo(ssid, psk)` | writes a whole `hostapd.conf`: `#OnOff=enable/disable`, `interface=wlan1`, `driver=nl80211`, `ssid=`, channel / band lines, `wpa=2` + `wpa_passphrase=` + `WPA-PSK` / `CCMP` when a password is given, else `wpa=0`; then `setUserData /data/hostapd.conf` | `0x32e3990`, template `0x32e3a78`-`0x32e3d88`, path `0x32e3da8` |
| `getTerminalNetworkingInfo` | reads `/data/wpa_supplicant.config` | log |
| `setTerminalNetworkingInfo(ssid, psk)` | writes `wpa_supplicant.config` (`ctrl_interface=/var/run/wpa_supplicant`, `ap_scan=1`, `update_config=1`, `network={ ssid=… psk=… }`) | `0x32e4468`, template `0x32e45c0`- |
| `getCommunicationModeInfo` | USB link speed (`/sys/…/udc/…/current_speed`), not Wi-Fi | `0x32e2b48` |
| connect / disconnect | the AP address `192.168.179.1` and `pkill wpa_supplicant` sit next to the connect code | `0x32df9f8`, `0x32dfa08` |

`setUserData` writes a file on the scanner through the same channel as the control API (the CGI
over Wi-Fi, the UVC extension unit over USB). The `/system/bin/cmd wifi connect-network` and
`svc wifi` strings are for Android-based Revopoint devices, not the POP 4 (no `/system/bin`).

Not seen yet: Revo actually switching (no switch in this PC's logs). Open [H]: whether Revo turns
the other mode off when it turns one on, whether it reboots the scanner after writing, and what
`pkill wpa_supplicant` at connect is for (it would explain why the station is down while on USB
or on the AP).

## 3. How ScanCraft can switch it

Everything needed is there over USB and over Wi-Fi: write the two files with the control shell
(ScanCraft's escaped `printf` pieces, §3.2, on both links), read them back, `sync`, then
`sync; reboot` (35 s). Writing has been tested live over USB only. Rules:

1. Change only the `#OnOff=` line (and, for joining, the `network={}` block). Keep everything
   else of `hostapd.conf`, so the SSID rewrite and fallback above keep working.
2. Never leave both modes off. Prefer turning the AP on together with the station, or switching
   only over USB, so a wrong network password cannot lock the scanner out over Wi-Fi.
3. USB is always a way back: the extension-unit shell does not depend on Wi-Fi [C], so a scanner
   with a bad config can be fixed over the cable. Deleting `/data/hostapd.conf` also brings the
   open factory AP back at the next boot [C, script].
4. Passphrases are typed by the user in the app and written only to the scanner; never logged,
   never in a project, capture record or commit.
5. Read back both files and `sync` before the reboot; after it, find the scanner by UDP discovery
   (station: the network's DHCP address; AP: `192.168.179.1`, the PC must join the scanner's SSID).

### 3.1 Live switch, 2026-12-06 [C]

With `examples/usb_wifi_mode.rs` over USB: `set ap=on station=off`, `reboot` (sent over the USB
shell: `sync`, `reboot`; the camera re-enumerated after about 12 s). With the USB data cable
unplugged the scanner opened its own network; the user's PC joined it and an older ScanCraft
build scanned over it at `192.168.179.1`. Back on USB, `restore` put both original files back
(access point off, station on). So: the flags work as the boot script says, and a restart over
USB works (the gap "no USB restart" in `open-issues.md` §4.3 is closed for this purpose).

### 3.2 In ScanCraft

- Driver API (vendor-neutral, `scancraft_driver::network`): `ScannerDevice::network_settings`,
  `change_network_settings(&NetworkChange)`, `restart`. Passwords travel as `Secret`, whose
  `Debug` hides the value. POP 4: `crates/scancraft-driver-revopoint/src/wifi.rs`.
- Reading: both files with `download=` (the CGI over Wi-Fi, the file channel over USB). Only
  "no such file" (`{download:-3}` over Wi-Fi; no bytes over USB, where an empty file reads the
  same and means the same: the boot script's default) counts as missing. A read that fails (no
  answer, busy, a broken reply) is an error: the form says "Could not read the Wi-Fi settings"
  and Apply is refused, because "missing" means the factory default (access point on) and the
  "never both off" check would otherwise pass on a wrong assumption (review 2026-12-06 #4).
- Writing (`wifi::write_file`), in three steps, each through the control shell:
  1. **Numbered piece files.** The text is cut into pieces of at most 140 characters per query
     and each piece is written to its own file `<dir>/.scw-<tag>.000`, `.001`, ... by one
     `printf <body> > <file>` command; then `cat <dir>/.scw-<tag>.* > <dir>/.scw-<tag>` joins
     them and the joined copy is read back and compared (retried up to 12 times). One file per
     piece because the scanner runs commands asynchronously: `>>` appends to one file arrived out
     of order (live over USB, 2026-12-06).
  2. **A staged script** written the same way (`.scw-<tag>-run`) keeps the old file as
     `<file>.scancraft-bak`, moves the new one into place, runs `sync` and removes the temporary
     files; it runs as one `sh` command so its steps keep their order. Nothing is replaced unless
     the staged copy matched.
  3. The file is read back.
- **Escaping of the pieces.** The `printf` format is not quoted. Letters, digits and `._,:@/` go
  as they are; every other byte (including space, `=`, `+`, `-`, quotes, `#`, `&`, `|`, `%`,
  `$`, `\`, newline, non-ASCII) goes as `\\ooo`: two backslashes and three octal digits. The
  shell turns the two backslashes into one and `printf` turns `\ooo` into the byte. In the query
  the backslashes travel as `%5C`, so a query holds only plain bytes, `%5C`, and `%20` / `%3E` in
  the `> <file>` part: the three escapes this firmware's CGI decodes (`device-internals.md` §1).
  Why: over Wi-Fi the query goes through reqwest / `url`, which percent-encodes `'`, `"`, `#`,
  `<`, `>`, space and non-ASCII in an http query again, and the CGI passes `%27` on literally:
  the first form, `printf '<body>'`, worked over USB (where the query reaches the CGI untouched)
  but would have failed every write over Wi-Fi (review 2026-12-06 #1). A raw `=` makes the CGI
  drop the whole command (it splits the query at `=`), so it is escaped as well. Checked offline:
  every byte 1-255 comes back exactly through Git Bash `sh`, `dash` and BusyBox 1.37 `sh`
  (`wifi.rs` test `pieces_reproduce_every_byte_through_sh`), and a whole write goes through
  reqwest into a stand-in CGI that decodes only those three escapes (`write_file_works_over_http`).
- **No private data in logs or errors.** The pieces carry the letters and digits of network
  names and passwords as they are, so they go through a quiet query path
  (`Control::cgi_quiet`): not in the capture transcript, not traced, a failed send logged and
  reported only as "printf piece N of M to <file>" with reqwest's error `without_url()`
  (review 2026-12-06 #2).
- **Tested live: over USB only** (2026-12-06, the earlier quoted form; the escaped form not yet
  on the scanner). Over Wi-Fi nothing has been written yet: the check is
  `wifi_settings --wifi <ip> selftest` with the USB data cable unplugged.
- What is written: the access point keeps its `hostapd.conf`; only `#OnOff=`, `wpa=` and
  `wpa_passphrase=` change (WPA2-PSK / CCMP as Revo writes it, `wpa=0` without a passphrase for
  an open network). Joining a network writes a whole `wpa_supplicant.config` in Revo's layout
  (WPA2 / WPA3 personal: `key_mgmt=WPA-PSK WPA-PSK-SHA256 SAE`, `ieee80211w=1`; open:
  `key_mgmt=NONE`); a network name outside printable ASCII is written in hex.
- Refused: both modes off, joining without a network name, passwords outside 8-63 printable
  ASCII characters or with a leading / trailing space, an access point change when
  `hostapd.conf` is missing, any change after a failed read. A mode turned on is written before
  the other one is turned off.
- Lock-out guard (rule 2 above, review 2026-12-06 #5): when the change leaves its own network off
  and joining a network on, and changes the network, its password or turns the access point off,
  the app accepts it over USB (the cable stays the way back) and over Wi-Fi only after the box
  "I have a USB cable at hand if it cannot join" is ticked. A "Show passwords" box shows what was
  typed. After Restart Scanner the hint ends with "If the scanner does not show up, connect the
  USB cable and change its Wi-Fi settings here."
- App: Connect stage, section **Scanner Wi-Fi** (`apps/scancraft/src/scanner_wifi.rs`), shown
  while a scanner is connected and nothing streams: "Open its own Wi-Fi network" with its name, a
  password state and a new password (or "No password"), "Join an existing Wi-Fi network" with
  network name and password, Apply, Restart Scanner (disconnects and says where to find the
  scanner). The log only says which parts changed.
- Live check: `examples/wifi_settings.rs` reads the settings over USB, or over Wi-Fi with
  `--wifi <ip>`, without printing names or passwords; `selftest` writes every risky byte to
  `/tmp` through the same path and compares. It takes the scanner lock.

## 4. Open

- A live switch with Revo Scan once, with the DSP / kernel log or a capture, to confirm §2's flow
  (does it set the other file's flag, does it reboot).
- Whether station + AP can really run together on this radio (the script allows it).
- Whether Revo Scan's own reader is happy with a `wpa_supplicant.config` ScanCraft wrote (same
  layout, so expected).
- Discovery and media rates in AP mode (`Control::new(ip)` with `192.168.179.1`).
- The escaped piece form on the scanner: `wifi_settings selftest` over USB, then
  `wifi_settings --wifi <ip> selftest` with the USB data cable unplugged (the first write over
  Wi-Fi), then Apply and Restart Scanner from the app window on both links.
