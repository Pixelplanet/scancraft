# Review fixes for the POP 4 USB link and the scanner Wi-Fi settings (2026-12-07)

Base: `dev` at `cad67bb`. Unit tests only; no scanner was available. A human has to check the
changes on the scanner (list at the end).

## 1. Laser modes without the HID command route (medium)

Problem: `usb::windows::open` leaves `hid: None` when `HidCommands::open` fails (or with
`SCANCRAFT_USB_COMMANDS=xu`), and shell commands then go over extension-unit selector 7, where
laser starts wedged the extension unit about one run in four. `new_usb` still offered Cross Lines
and Single Line, and the media check followed the same table.

Changes:
- `modes::pop4_modes_usb_for(commands_on_hid)`: with `false`, Cross Lines and Single Line are
  `NotImplemented(NO_HID_REASON)` ("...HID command interface could not be opened... Connect over
  Wi-Fi"). `pop4_modes_usb()` stays the HID table. `modes::usb_refusal_for(layout, commands_on_hid)`
  derives the stream refusal from the same table (`usb_refusal` keeps the old signature).
- `UsbLink::commands_on_hid()` (`usb/windows.rs`); `UsbMedia` carries it, `supports` uses
  `refused_over_usb(layout, commands_on_hid, experimental)`; `new_usb` sets
  `capabilities.modes = pop4_modes_usb_for(link.commands_on_hid())` and logs a warning.
- `SCANCRAFT_EXPERIMENTAL_MODES` is unchanged and remains the explicit opt-in (it skips both the
  `start_scan` capability check and the media refusal).
- User-visible reason: the mode list shows "Not available yet: <reason>" (existing
  `scan_modes::options`), and the connect message (`app.rs::connect_message`) now reads
  "Connected to POP 4 (USB (...)) · Cross Lines and Single Line are not available over this USB
  link: <reason>" in the warning tone.

Tests: `modes::tests::without_the_hid_route_the_laser_modes_are_not_offered_over_usb` (table and
stream refusal, all tracking x object combinations), `usb::windows::tests::without_the_hid_route_the_transport_refuses_the_laser_streams`
(Windows only; type-checked here with `cargo check --tests --target x86_64-pc-windows-gnu`, not run),
`app::tests::the_connect_message_says_why_the_laser_modes_are_off_over_usb`.

## 2. Idle USB connection and the scanner lock (low)

`RevopointDevice::idle_usb_lock`: over USB, when this device holds no lock (not streaming),
`network_settings`, `change_network_settings` and `restart` take the scanner lock for the call
(error: `cannot <what> over USB: the scanner is in use by <holder> (<lock file>)`, before any
command is sent). `restart` takes it (or keeps the one a stream holds) before `shut_down_stream`
and lets go after `reboot_now`. Wi-Fi links take no lock (unchanged).

Tests (both fail with the guard disabled, checked): `idle_usb_network_calls_are_refused_while_another_client_holds_the_scanner`
(all three refused, nothing sent), `idle_usb_network_calls_hold_the_lock_only_while_they_run`
(every query, including sync and reboot, ran with the lock file present; free afterwards),
`wifi_network_calls_take_no_scanner_lock`.

## 3. Lock-out guard and the access-point password (low)

`ScannerWifi::lockout_kind()` (`Lockout::{Station, AccessPointPassword}`); `lockout_risk()` is
`lockout_kind().is_some()`. New case: own network on, joining off, a new non-empty password in the
form, connected over Wi-Fi: Apply needs the confirmation box, with its own wording ("A typo in the
new password of the scanner's own network leaves only the USB cable..."). An open network and a
joined network that stays on are no risk. Side effect: switching from joining to the own network
with a new password also asks (same danger: the host must join it with that password); the existing
test `switching_to_the_access_point_with_a_password` now confirms first.

Tests: `a_new_access_point_password_as_the_only_way_back_needs_usb_or_a_confirmation`.

## 4. Doc

`docs/tasks/2026-12-06-usb-modes.md` line 169 cited a non-existent commit `83982eb`; it now lists
e6407b3, 4729ed3, 635c901, 5f022e7, 3187f11, 62d4242, 685368e, 29e0da8 (all exist on `dev`).

## Rerun

```
cargo test --release -p scancraft-driver-revopoint --lib
cargo test --release -p scancraft --bin scancraft -- scanner_wifi connect_message
cargo check --tests --target x86_64-pc-windows-gnu -p scancraft-driver-revopoint   # needs gcc-mingw-w64-x86-64
```

## To check on the scanner

- Rename or disable the HID interface (or set `SCANCRAFT_USB_COMMANDS=xu`): after connect the status
  line shows the reason, Cross Lines / Single Line are greyed with it, Full-field and Hybrid still run.
  With `SCANCRAFT_EXPERIMENTAL_MODES=1` the laser modes start again.
- With another ScanCraft process streaming over USB: Scanner Wi-Fi Read / Apply / Restart report who
  holds the scanner instead of sending commands.
