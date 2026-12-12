# ScanCraft

**Open 3D scanning software, written in Rust.** ScanCraft runs a 3D scanner live, tracks and fuses
the scan as you move, and takes the result through cleanup, alignment and meshing to a file you
can print or model with. The software is vendor-neutral: scanner support lives in driver crates,
and the rest of the application does not know which scanner it talks to.

The first supported scanner is the **Revopoint POP 4**, over USB and Wi-Fi. Its driver was written
for interoperability, from our own analysis of a POP 4 we own and of how a licensed copy of Revo
Scan talks to it (network and USB traffic, logs, the program itself). It contains no Revopoint
code and needs no vendor SDK.

> **Status: early and moving fast.** Handheld scanning works with Full-field HD and Cross Lines
> using marker tracking. From scan to solid mesh, the whole chain works on real scans. Several
> modes have not been tried handheld yet; see [What works](#what-works) and the
> [Roadmap](#roadmap). Expect rough edges, and please [tell us about them](CONTRIBUTING.md).

![ScanCraft scanning the simulator's turntable scene](docs/images/scan-capturing.png)
*Scanning the built-in simulator's turntable scene: camera view on the left, the model growing in
the 3D view. The three smaller pictures below use the published real test scans.*

| Choose a scan mode | Align the passes | Make a solid |
| --- | --- | --- |
| ![Scan Setup](docs/images/scan-setup.png) | ![Align](docs/images/align.png) | ![Mesh](docs/images/mesh-solid.png) |

## What it does

A project goes through six stages, each a tab in the window. A project holds one or more
**passes**: a pass is one continuous scan, for example the top of an object, then the bottom after
you turn it over. The passes are cleaned one by one, then aligned and merged into one model.

| Stage | What happens there |
| --- | --- |
| **Connect** | Find the scanner on USB or the network. A built-in simulator works without one. |
| **Scan** | Pick a scan mode, look at the preview, capture passes. Tracking and fusion run live. While the scanner streams, its Play button starts and stops a capture and + / − / M step the exposure. By default every pass keeps its raw recording, so it can be replayed exactly later. |
| **Clean** | Cut away the table (*Plane Cut* finds it by itself), keep only the object (*Isolate Object*), crop, remove stray points. AI segmentation (SAM 2.1) is an optional download of about 600 MB that runs on your PC; your scans and images are not uploaded. |
| **Align** | Put the passes together: automatically from their shape (*Align All*), from marker stickers, or from point pairs you pick. It warns when a placement is only a guess, for example on a symmetric part. Also: set the part upright (*Auto Orient*, or on planes and axes you pick) and correct the scale from lengths you measured. |
| **Mesh** | *Reconstruct* builds a surface that keeps fine relief. *Make Solid* builds a watertight solid and fills the spots where marker stickers were, following the curvature. *Fill Holes* closes the holes you pick. |
| **Export** | Point clouds (PLY) and meshes (PLY, OBJ, STL). |

Around that: project files and single-file bundles, tabs, undo with a history timeline, crash
recovery, safe use of projects in a shared folder. *Import Scan* brings in scans from other
software (PLY / OBJ / STL), together with Revo Scan's marker file when it sits beside the scan.

## What works

State in December 2026, on a Revopoint POP 4 with firmware **v5.3.99.20261010**. This is the only
firmware we have tested. Revo Scan installs firmware updates, and an earlier update changed how
the scanner takes commands, so on another version please send a scan report before you rely on
it.

| Scan mode | Tracking | State |
| --- | --- | --- |
| **Full-field HD** (structured light, depth computed on the scanner) | Marker | Works, scanned handheld over USB. About 12.5–14 fps over USB and Wi-Fi; about half of those frames repeat the previous image. |
| | Feature | Runs on a turntable. Handheld only tried on the older firmware. |
| | Color, Global Marker | Run on a static scene. Handheld not tried yet; the Global Marker map workflow has only run on the simulator. |
| **Cross Lines** (laser lines, depth computed on the PC) | Marker | Works, scanned handheld over USB. |
| | Global Marker, Color | Run on a turntable. Handheld not tried yet. |
| **Single Line** (one laser line) | Marker, Global Marker | Run on a turntable. Handheld not tried yet. |
| **Hybrid HD** (dots and stripes, depth computed on the PC) | Feature, Color | Run on a static scene, about 10–12 fps. Handheld not tried yet. |
| **VCSEL Rapid** (IR dots, stereo on the PC) | Feature, Color | Wi-Fi only, about 10 fps. Over USB the scanner sends too slowly so far. Handheld not tried yet. |

**How accurate is it?** The aim is that the scanned surface itself is right, so results are
compared with laser scans and marker positions:

- **Handheld USB scan, Cross Lines + Marker:** ScanCraft's points lie a median 0.2 mm from Revo
  Scan's result on the same scan. This counts the points within 10 mm of Revo's cloud.
- **Same handheld scan, Full-field HD + Marker:** a median 0.3 mm from the laser surface.
- **Aligning:** with the three published Revo Scan scans of a test part, *Align All* places them
  within 0.2–0.6 mm of where Revo Scan's marker stickers put them.

Details, numbers and the open points per mode:
[docs/architecture/scan-modes.md](docs/architecture/scan-modes.md).

**Other scanners:** if your scanner's software exports point clouds or meshes, you can use the
Clean, Align, Mesh and Export stages today through *Import Scan*. The biggest step the project
could take next is a live driver for another scanner; see
[Adding a scanner](docs/guides/adding-a-scanner.md).

**Platforms:** Windows 10/11 x64 is the main platform: installer, USB and GPU AI segmentation. A
Linux build can be made from source (`packaging/cross/build_linux_tarball.sh`). The app and the
simulator run there, but the Wi-Fi driver has not been used with a scanner from Linux yet, and USB
is Windows-only. macOS has not been tried.

## Get it

**What you need:** a Windows 10/11 x64 PC with graphics that support DirectX 12 or Vulkan; recent
integrated graphics is enough. A POP 4 is optional: the simulator and imported scans work without
one.

**Prebuilt:** on the [Releases page](https://github.com/Pixelplanet/scancraft/releases), take the
newest entry named *ScanCraft …*. The *Test data* and *AI models* entries are downloads that the
tests and the app fetch themselves. The current build, the 0.3.0 test build of 2026-12-01,
connects over **Wi-Fi only** and is far behind this README. It has none of the December work: no
USB, no scanner buttons, no new Scan Setup. Until the next release,
[build from source](#build-from-source) for the current state. The program is not code-signed, so
Windows SmartScreen may ask for confirmation (*More info → Run anyway*).

**Try it without a scanner:**

```powershell
scancraft.exe --mock
```

starts a simulated scanner: a turntable scene with markers, depth, IR and colour. The following
command writes a small project with two synthetic passes, to try Clean, Align and Mesh:

```powershell
scancraft.exe --demo-project C:\ScanCraftDemo
```

Real scans to try the later stages on are published as [test data](testdata/README.md).

**With a POP 4:**
1. Close Revo Scan, since only one program may talk to the scanner at a time.
2. Start ScanCraft.
3. Use *Connect → Find Scanners*.

The two connections:
- **USB:** plug it in. Windows' own drivers are used, so there is nothing to install.
- **Wi-Fi:** the scanner either joins your network or opens its own access point. Set this once
  over USB under *Connect → Scanner Wi-Fi*; Revo Scan is not needed. Unplug the USB cable for
  Wi-Fi, because the scanner turns Wi-Fi off while the cable is connected.

If the scanner stops answering, see
[what to do](CONTRIBUTING.md#if-the-scanner-stops-answering); never unplug it while it streams.

More: installer options, command-line options, where ScanCraft keeps its files
([docs/guides/command-line.md](docs/guides/command-line.md)).

## Build from source

Install [Rust](https://rustup.rs). On Windows use the MSVC toolchain with the Visual Studio C++
build tools. `rust-toolchain.toml` pins the version and rustup fetches it. Then:

```powershell
git clone -b dev https://github.com/Pixelplanet/scancraft
cd scancraft
cargo run --release -p scancraft
```

`dev` is the newest state and what this README describes; `main` only moves forward after a test
build. The first build takes a while and needs several GB of disk for `target/`.

**Tests:** `cargo test --release --workspace` runs them. None needs a scanner; tests that need real
data or a GPU are `#[ignore]`d. One test searches the network and USB for a POP 4, so run the
tests while no program is streaming from a scanner.

**Installer:** `packaging/windows/build_release.ps1` builds it (needs
[Inno Setup 6](https://jrsoftware.org/isinfo.php)). A Linux machine can build the Windows release
too ([packaging/cross/README.md](packaging/cross/README.md)).

## How it is organised

| Path | What |
| --- | --- |
| `apps/scancraft` | the desktop application (egui / wgpu) |
| `crates/scancraft-driver` | the driver interface every scanner implements, the mode model, the simulator, the conformance kit (`examples/conformance.rs`) |
| `crates/scancraft-driver-revopoint` | the POP 4 driver (USB and Wi-Fi) and its device test tools in `examples/` |
| `crates/scancraft-driver-template` | a starting point for a new driver |
| `crates/scancraft-slam`, `-pipeline`, `-markers`, `-color` | tracking and fusion |
| `crates/scancraft-stereo`, `-hybrid`, `-laser` | depth computed on the PC |
| `crates/scancraft-align`, `-fusion`, `-mesh` | alignment, cleanup, meshing |
| `crates/scancraft-segment` | AI segmentation (SAM 2.1 on ONNX Runtime + DirectML) |
| `crates/scancraft-io`, `-render`, `-ui`, `-splat` | files, 3D view, UI kit, Gaussian splats |
| `crates/scancraft-synth` | synthetic test scenes with exact ground truth, for measuring the algorithms |
| `docs/` | protocol notes, architecture, reports; start at [docs/README.md](docs/README.md) |

Where the project stands in detail: [docs/STATUS.md](docs/STATUS.md) and
[docs/HANDOFF.md](docs/HANDOFF.md). How the scanner behaves on the wire:
[docs/protocol/](docs/protocol/).

## Roadmap

A rough order, not dates. The detailed list with evidence is
[docs/open-issues.md](docs/open-issues.md).

**Now**
- **Turntable with markers on the turntable and on the table.** These are two marker groups, so
  the scanner and the turntable can both move.
- **A simpler main window:** no permanent side panel, more room for the camera view and the pass
  list.
- **A new Windows release** with USB, the scanner buttons and the new Scan Setup.

**Next**
- **The remaining POP 4 modes handheld:** Single Line, Hybrid HD, VCSEL over USB, Feature and
  Color tracking.
- **The Global Marker map workflow** tested on the scanner.
- **Fine-tuning every mode.** It uses agreed test objects for Feature and Color tracking, and one
  reference object scanned in every mode against a laser + marker ground truth.
- **Automatic exposure** for the structured-light modes.
- **Separating generic logic from scanner-specific facts.** Tracking, fusion, turntable logic, AI
  masking and evaluation become shared. A new scanner then needs only a driver and a description
  of its hardware.

**Later**
- **Turning the object by hand while scanning:** Feature / Color tracking follows the object, and
  AI segmentation removes your hand.
- **Mesh editing tools**, for example painting areas to treat differently before *Make Solid*.
- **Revopoint's motorised Bluetooth turntable** (*Auto Turntable* in Revo Scan), which is not
  supported yet. Turntable scanning works today with any turntable that has markers on it.
- **Drivers for other scanners** (help wanted).

## Getting help

Questions, ideas and "is this normal?" are welcome as a
[GitHub issue](https://github.com/Pixelplanet/scancraft/issues/new/choose). Pick *Scan report* or
*Bug report* if one fits; otherwise open a blank issue. Please do not post whole log files: they
contain your scanner's serial number
([what to leave out](CONTRIBUTING.md#what-not-to-post-publicly)).

## Contributing

Help is very welcome, and you do not need to write code to help. What helps most right now:

1. **Scan reports from POP 4 owners:** a mode, an object, what happened, whether it worked or
   not. A pass keeps its recording, so we can replay exactly what the tracker saw.
2. **Owners of other scanners:** try *Import Scan* with your scanner's exports, or start a driver
   with [the guide](docs/guides/adding-a-scanner.md).
3. **Test objects and reference scans** that can be shared publicly.
4. **Code:** meshing, tracking, Linux and macOS, the UI.

How to report, what to include and how to send code: [CONTRIBUTING.md](CONTRIBUTING.md).

## Licence and legal

MIT or Apache-2.0, at your option ([LICENSE-MIT](LICENSE-MIT),
[LICENSE-APACHE](LICENSE-APACHE)). Third-party notices: `apps/scancraft/ATTRIBUTION.md`.

ScanCraft is an independent project, not affiliated with, endorsed by or supported by Revopoint.
Revopoint, POP 4 and Revo Scan are trademarks of their respective owners. They are used here only
to name the hardware and software ScanCraft works with.

ScanCraft is provided as is, without warranty (see the licence files), and you use it with your
scanner at your own risk. What the driver does on a POP 4:
- It sends commands through the scanner's own control interface, which runs them with full
  (root) rights.
- It changes camera and projector settings, which last until the next mode change or restart.
- It writes short temporary files in `/tmp`.
- It restarts the scanner when you ask for one.

ScanCraft does not install or change the scanner's firmware. The only settings it stores on the
scanner are the Wi-Fi settings you change yourself in the *Scanner Wi-Fi* card. USB always stays
the way back.
