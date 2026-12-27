# ScanCraft

Open-source 3D scanning software in Rust, built to be vendor-neutral: scanner support lives in
driver crates, the application (capture, tracking, alignment, cleanup, meshing, export) does not
know which scanner it talks to. The first driver is for the **Revopoint POP 4** over Wi-Fi and,
on Windows, USB (Windows' own drivers, nothing to install), written from our own protocol analysis
of hardware we own, for interoperability.

Status: work in progress (0.4.0). Every POP 4 scan mode starts, streams and tracks a static scene
over Wi-Fi, and every mode except VCSEL Rapid also over USB on Windows. Real moving scans so far:
Full-field HD + Marker (hand-held over USB, firmware v5.3.99), Full-field HD + Feature (hand-held
over Wi-Fi on the older firmware v5.3.94), Cross Lines + Marker (hand-held and on a turntable) and
Hybrid HD + Feature / Color (hand-held over USB; the Feature pass was not good and tracking broke
down in the Color pass, both before the tracking was tightened, not retested). Scan Setup marks
VCSEL Rapid, Hybrid HD, Cross Lines, Single Line and Color tracking "Handheld untested" and Global
Marker "Simulator only". Turntable scanning with markers on the turntable and on the table is new
in 0.4.0 (tested on the simulator and on replays; a live check is open). See
[docs/architecture/scan-modes.md](docs/architecture/scan-modes.md).

## What it does

- **Scan:** a POP 4 over Wi-Fi or USB, hand-held or on a turntable (Motion: Handheld / Turntable /
  Auto), with Feature, Marker, Global Marker (a marker map captured once, or imported from Revo
  Scan; so far tested on the simulator and on a replay only) or Color tracking. Every scan of a real scanner records its raw streams into the project
  and can be replayed without the scanner.
- **Clean:** Plane Cut (the table), Isolate Object, Remove Strays / Outliers, Crop Box, and AI
  Segment (SAM 2.1 on your own PC, an optional download of about 600 MB).
- **Align:** Align All over several passes (also the two sides of a thin wall), Orient.
- **Mesh:** Reconstruct, Make Solid (watertight, marker stickers filled), Fill Holes.
- **Export:** point cloud (PLY), mesh (PLY, OBJ, STL). Projects are `.scancraft` folders or
  `.scancraftz` bundles.

## Run it

**Prebuilt (Windows x64):** from the
[Releases page](https://github.com/Pixelplanet/scancraft/releases), either

- `ScanCraft-Setup-<version>.exe` — a classic installer: choose the folder, install for yourself
  (default, no administrator rights, `%LOCALAPPDATA%\Programs\ScanCraft`) or for all users
  (Program Files), the Start menu folder, a desktop shortcut, the file types and, unchecked by
  default, *Download the AI models (about 600 MB) on first start*; uninstall under
  *Settings → Apps* (projects, recordings and settings are kept). It upgrades an earlier ScanCraft
  install in place; an install made by the old IExpress setup (0.2.0 / early 0.3.0) is removed
  first. The program is not code-signed, so Windows may ask for confirmation
  (*More info → Run anyway*); or
- the portable zip — unpack it anywhere and start `scancraft.exe`.

- `scancraft.exe` — start, then *Connect → Find Scanners*: it lists a POP 4 on USB (Windows) and
  on the same network as the PC (Wi-Fi). Over USB every mode except VCSEL Rapid is offered. Only
  the POP 4 is supported; another Revopoint camera on the same USB ID (MetroX) is not listed (the
  check that tells the two apart has not yet been run with a real POP 4: if a USB scanner is not
  listed, connect over Wi-Fi and report it).
- Double-click a project file (`<name>.scancraft`, in the project folder) or a bundle
  (`<name>.scancraftz`, the whole project in one file) — the installer registers both. While
  ScanCraft runs, it opens as a new tab there; a second app is never started (only one program may
  use the scanner). `scancraft.exe <project file, bundle or folder>` does the same (options such
  as `--mock` or `--connect` then are not applied: the running app says so);
  `--new-instance` starts a second app anyway.
- A project open on another PC (a shared folder) can be opened read-only, or taken over after a
  warning naming that PC; a save over a version someone else saved asks first (Save Anyway /
  Save As…).
- `scancraft.exe --connect <scanner ip>` — connect to a known address at start.
- `scancraft.exe --mock` — a built-in simulated scanner, to try the app without hardware.
- `ScanCraft (record).bat` (Start menu: *ScanCraft (record raw streams)*) — as the first, and the
  raw stream of every scan whose project does not record it itself is written to
  `%LOCALAPPDATA%\ScanCraft\recordings` for later analysis (large: several MB per second over Wi-Fi, more over USB).
  Set `SCANCRAFT_RECORD_DIR` to record elsewhere.
- The command-line modes (`--replay-pass`, `--demo-project`) print into the terminal they were
  started from, although the program opens no console window of its own. Its log is in
  `%LOCALAPPDATA%\ScanCraft\logs`.

The zip also contains the command-line tools `mode_check.exe`, `stream_probe.exe`, `live_scan.exe`
(scanner checks), `merge_ply.exe` (align and merge scan files) and `solid_ply.exe` (Make Solid
without the app); see the zip's README.txt and [docs/HANDOFF.md](docs/HANDOFF.md).

**From source:** install [Rust](https://rustup.rs) (MSVC toolchain with the Visual Studio C++
build tools; the toolchain is pinned in `rust-toolchain.toml` and rustup installs it
automatically), then

```
cargo run --release -p scancraft
```

The first build takes a while (the Gaussian-splat trainer pulls in a GPU compute stack).
`cargo test --workspace` runs the tests; none of them needs a scanner. To build the installer and
the portable zip yourself (Windows; the installer needs [Inno Setup 6](https://jrsoftware.org/isinfo.php),
without it the script falls back to the old per-user IExpress installer and says so). The icon is
`packaging/icons/scancraft.png` / `.ico` (see the README there to replace it):

```
powershell -ExecutionPolicy Bypass -File packaging\windows\build_release.ps1 -Out <folder>
```

## What works on the POP 4 (firmware v5.3.99)

| Light source | Tracking modes | Depth computed | Wi-Fi | USB (Windows) |
| --- | --- | --- | --- | --- |
| Full-field HD | Feature, Marker, Global Marker, Color | on the scanner | ~13 fps | ~12.5 fps |
| VCSEL Rapid | Feature, Color | on the PC (stereo) | ~10 fps | not offered (the scanner sends ~1.9 fps) |
| Hybrid HD | Feature, Color | on the PC (dots + stripes) | ~12 fps | ~10 fps |
| Cross Lines | Marker, Global Marker, Color | on the PC (laser lines) | yes | yes |
| Single Line | Marker, Global Marker | on the PC (laser line) | yes | yes |

Measured on a static scene (rates: 2026-12-07 Wi-Fi run and the USB tables of 2026-12-04..11).
Open items and numbers:
[docs/architecture/scan-modes.md](docs/architecture/scan-modes.md).

## Repository layout

| Path | What |
| --- | --- |
| `apps/scancraft` | the desktop application (egui / wgpu) |
| `crates/scancraft-driver` | scanner driver interface, mode model, mock scanner |
| `crates/scancraft-driver-revopoint` | POP 4 driver, and `examples/` with the device test tools |
| `crates/scancraft-slam`, `-pipeline`, `-markers`, `-color` | tracking and fusion |
| `crates/scancraft-stereo`, `-hybrid`, `-laser` | depth computed on the PC |
| `crates/scancraft-align`, `-mesh`, `-io`, `-splat`, … | alignment, meshing, export, splats |
| `docs/` | protocol notes and architecture; start at [docs/README.md](docs/README.md) |
| `tools/scanner` | shell helpers for the scanner (remote shell, DSP log, restart) |

## Contributing

Help is welcome, and most of it needs no scanner: there is a simulated one, a set of synthetic
scenes and published real scans. [CONTRIBUTING.md](CONTRIBUTING.md) explains the setup, the tests,
the test data and how to send a change. Pull requests go to the `dev` branch.

The maintainers' own agents also follow [AGENTS.md](AGENTS.md) and
[docs/HANDOFF.md](docs/HANDOFF.md).

## Licence

MIT or Apache-2.0, at your option ([LICENSE-MIT](LICENSE-MIT), [LICENSE-APACHE](LICENSE-APACHE)).
Third-party notices: `apps/scancraft/ATTRIBUTION.md`.
