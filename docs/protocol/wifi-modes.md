# POP 4 Wi-Fi modes: own access point or join a network (2026-12-06)

How the scanner decides between broadcasting its own Wi-Fi (access point, "host") and joining an
existing network (station, "client"), and how Revo Scan changes it. Open item: `open-issues.md`
§4.8. Tags: [C] confirmed on our scanner or in Revo's files, [I] inferred, [H] hypothesis.

Sources: the scanner's boot script `/vendor/usr/bin/zx_start.sh` and its config files, read over
USB with `crates/scancraft-driver-revopoint/examples/usb_netinfo.rs` (read-only, redacts network
names, passphrases, MACs, serials); Revo Scan 6's `3DCamera.dll` (file version 3.2.427.0) strings;
Revo's `sdk.log` (`%LOCALAPPDATA%\Revopoint\RevoScan6\logs`). Firmware v5.3.99.20261010. No
switch was performed for this note.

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

Our scanner today: `hostapd.conf` `#OnOff=disable`, `wpa_supplicant.config` `#OnOff=enable` with
one network (WPA2/WPA3 PSK) [C]. While connected over USB neither `hostapd` nor `wpa_supplicant`
was running and both interfaces were down [C]; what stops them on USB is not found yet (not in
`zx_start.sh`; [H] `zxmain` or Revo's USB connect, see §2).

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

Everything needed works over USB and over Wi-Fi: write the two files with the control shell
(`UsbShell::write_file` over USB; `/tmp/.longCmd.sh` + `cp` over Wi-Fi), read them back, `sync`,
then `sync; reboot` (35 s). Proposed rules:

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

## 4. Open

- A live switch with Revo Scan once, with the DSP / kernel log or a capture, to confirm §2's flow
  (does it set the other file's flag, does it reboot).
- Whether station + AP can really run together on this radio (the script allows it).
- What stops Wi-Fi while USB is connected, and whether the POP 4 runs Wi-Fi on a power bank
  without the USB data link.
- Discovery and media rates in AP mode (`Control::new(ip)` with `192.168.179.1`).
