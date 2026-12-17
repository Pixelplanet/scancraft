ScanCraft @VERSION@ (build of @DATE@) - Windows x64
https://github.com/Pixelplanet/scancraft

INSTALLING
  ScanCraft-Setup-@VERSION@.exe   Classic installer. Choose the folder, install for yourself
                                  (default, no administrator rights:
                                  %LOCALAPPDATA%\Programs\ScanCraft) or for all users
                                  (Program Files, needs administrator rights), the Start menu
                                  folder, a desktop shortcut and the file types (.scancraft,
                                  .scancraftz). Uninstall under Settings > Apps; projects,
                                  recordings and settings (%LOCALAPPDATA%\ScanCraft) are kept.
                                  An earlier install is upgraded; one made by the old
                                  IExpress setup is removed first (its "recordings" folder
                                  is kept).
                                  Silent: /VERYSILENT /CURRENTUSER [/DIR=<folder>]
                                  [/TASKS="desktopicon,assoc,aidownload"]
                                  aidownload: download the AI models (about 600 MB) on first
                                  start; unchecked by default, Setup itself downloads nothing.
  Portable zip                    Unpack anywhere and start scancraft.exe; nothing is installed.
  Windows may warn that the publisher is unknown (the program is not code-signed):
  "More info" > "Run anyway".

STARTING
  scancraft.exe                     Start, then Connect > Find Scanners. A POP 4 on USB
                                    (Windows) is found directly; over Wi-Fi scanner and PC
                                    must be on the same network. Over USB every mode except
                                    VCSEL Rapid is offered. (The check that tells a POP 4
                                    from a MetroX has not yet been run with a real POP 4: if a
                                    USB scanner is not listed, connect over Wi-Fi and report it.)
  scancraft.exe --connect <ip>      Connect to a scanner at a known address.
  scancraft.exe --mock              Built-in simulated scanner (no hardware needed).
  scancraft.exe <project>           Open a project file (.scancraft), bundle
                                    (.scancraftz) or project folder. The installer
                                    registers both file types: a double-click opens
                                    them, in the running ScanCraft as a new tab.
  scancraft.exe --replay-pass <project> <pass id>
                                    Replays a scanned pass from its raw recording (no
                                    window) and compares the poses with the live run.
  "ScanCraft (record).bat"          As scancraft.exe (Start menu: "ScanCraft (record raw
                                    streams)"), and when the project's own recording is
                                    switched off, the raw stream of every scan goes to
                                    %LOCALAPPDATA%\ScanCraft\recordings (or to the folder in
                                    SCANCRAFT_RECORD_DIR, when set).
  ScanCraft opens no console window. The command-line modes (--replay-pass,
  --demo-project) print into the terminal they are started from. PowerShell and cmd do
  not wait for it: add "| more" (or "> file.txt") to wait for the end. The log is in %LOCALAPPDATA%\ScanCraft\logs.

RAW RECORDINGS
  Every scan with a real scanner is recorded into the project (pass-<n>\raw.bin,
  raw_rgb.bin, with capture.json, tracking.csv and the calibration), about 6-8 MB
  per second over Wi-Fi, more over USB (larger frames, more of them; the recording is
  compressed). Switch: "Record raw streams of real scanners" in the Save Project
  card. It needs 2 GB free to start and stops below 1 GB (scanning goes on).

BEFORE SCANNING WITH A REVOPOINT POP 4
  - Close Revo Scan. Only one program can use the scanner at a time.
  - Always end a scan with Stop in the app. Do not close the window or kill the
    program in the middle of a scan: the scanner can stop sending images until it
    is restarted.
  - Over USB: do not unplug the cable during a scan; end it with Stop first.
  - Laser modes (Cross Lines, Single Line): the scanner's own laser model is read at
    connect, so points should appear from the first frame (checked on recorded passes; a
    live check is still open). Only when the scanner does not give it, ScanCraft measures the laser geometry from the markers while you sweep slowly over them
    (the pill says "Calibrating the laser lines") and keeps it.

NEW IN 0.4
  - USB on Windows (Windows' own drivers): Full-field HD, Hybrid HD, Cross Lines and Single
    Line, with colour; VCSEL Rapid is not offered over USB.
  - Turntable scanning (Motion: Handheld / Turntable / Auto), with markers on the turntable
    and on the table around it (simulator and replays; live check open).
  - Global Marker workflow (simulator and an offline replay only, not yet tried live):
    Capture Marker Map, or Import Revo Markers; later passes track against the map and
    need no Align.
  - The scanner's own buttons: Play (start / stop a capture), + / - and M (which setting
    + / - change).
  - Raw recordings are compressed while you scan; older recordings still open.
  - Align places the two sides of a thin wall that share no surface.

MERGING SCANS
  - Scan the object several times from different sides (for example flipped) as
    passes of one project, then Align > Align All. The table is removed
    automatically ("Use whole scene" turns that off). The report shows which pairs
    were measured, which were connected through another pass, and the wall
    thickness when an inside and an outside scan meet.
  - Import Scan (PLY, OBJ, STL) adds someone else's scan as a pass; Add Project
    appends the passes of another ScanCraft project. Type or drop the file path.
  - Refine shows a preview first; Merge builds one cloud from all aligned passes.

STATUS
  Work in progress (0.4.0). Every POP 4 scan mode starts, streams and tracks a static scene
  over Wi-Fi, and every mode except VCSEL Rapid also over USB on Windows (firmware
  v5.3.99). Real moving scans so far: Full-field HD + Marker
  (hand-held, USB, v5.3.99), Full-field HD + Feature (hand-held, Wi-Fi, older firmware
  v5.3.94), Cross Lines + Marker (hand-held and on a turntable) and Hybrid HD + Feature /
  Color (hand-held, USB; the Feature pass was not good and tracking broke down in the Color
  pass, both before the tracking was tightened, not retested). Scan Setup marks VCSEL Rapid,
  Hybrid HD, Cross Lines, Single Line and Color tracking "Handheld untested" and Global
  Marker "Simulator only". Turntable scanning with markers on the turntable and the table
  is new in 0.4.0 (simulator and replays; live check open). Details:
  docs/architecture/scan-modes.md, docs/architecture/merge-and-ai.md and
  docs/HANDOFF.md in the repository.

TOOLS (command line, folder "tools")
  mode_check.exe <ip|usb> <light> <tracking> <object> [frames] [color]
      Runs one mode through the same code as the app and reports frames, geometry and
      tracking. Unlike the app it also starts modes that are not offered (for example
      VCSEL Rapid over USB); such runs are for tests only and can leave the scanner needing
      a restart. Add the word color as the sixth argument to stream the colour camera too.
      light: fullfield | vcsel | hybrid | cross | single
      tracking: feature | marker | global | color     object: general | dark | ...
      Example: mode_check.exe 192.168.1.50 vcsel feature general 60
      Example over USB: mode_check.exe usb fullfield feature general 60
      Set MODE_CHECK_VERBOSE=1 for one line per frame.
  mode_check.exe discover
      Lists the scanners found on USB and Wi-Fi.
  live_scan.exe <ip> [frames]
      Minimal Full-field capture with a flatness check.
  stream_probe.exe
      Opens any stream format and reports what arrives (for protocol work; run it
      without arguments for usage).
  merge_ply.exe <out_dir> <scan.ply> <scan.ply> ... [--whole-scene] [--reference i]
      Aligns and merges scan files without the app and writes the merged cloud,
      per-scan colours and an alignment report.
  solid_ply.exe <in.ply> <out_dir>
      Make Solid without the app: a watertight solid (solid.ply, solid.stl, report.json)
      from merged, oriented scans (binary PLY with normals).
  Let the scanner tools finish by themselves; do not press Ctrl-C while they stream.

Licence: MIT or Apache-2.0 (LICENSE-MIT, LICENSE-APACHE). Third-party notices: ATTRIBUTION.md and THIRD-PARTY-LICENSES.html; embedded font licence texts are in licenses/.
