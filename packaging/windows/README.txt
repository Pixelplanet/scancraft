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
                                  An install made by the 0.3.0 setup is removed first (its
                                  "recordings" folder is kept).
                                  Silent: /VERYSILENT /CURRENTUSER [/DIR=<folder>]
                                  [/TASKS="desktopicon,assoc"]
  Portable zip                    Unpack anywhere and start scancraft.exe; nothing is installed.
  Windows may warn that the publisher is unknown (the program is not code-signed):
  "More info" > "Run anyway".

STARTING
  scancraft.exe                     Start, then Connect > Find Scanners.
                                    Scanner and PC must be on the same network.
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
  per second. Switch: "Record raw streams of real scanners" in the Save Project
  card. It needs 2 GB free to start and stops below 1 GB (scanning goes on).

BEFORE SCANNING WITH A REVOPOINT POP 4
  - Close Revo Scan. Only one program can use the scanner at a time.
  - Always end a scan with Stop in the app. Do not close the window or kill the
    program in the middle of a scan: the scanner can stop sending images until it
    is restarted.
  - Laser modes (Cross Lines, Single Line): the first time on a new PC, do one short
    scan with the "Normal" object preset on a matte, light scene. The laser geometry
    is measured once (a few seconds, no points appear meanwhile) and then kept.

MERGING SCANS (new in 0.2)
  - Scan the object several times from different sides (for example flipped) as
    passes of one project, then Align > Align All. The table is removed
    automatically ("Use whole scene" turns that off). The report shows which pairs
    were measured, which were connected through another pass, and the wall
    thickness when an inside and an outside scan meet.
  - Import Scan (PLY, OBJ, STL) adds someone else's scan as a pass; Add Project
    appends the passes of another ScanCraft project. Type or drop the file path.
  - Refine shows a preview first; Merge builds one cloud from all aligned passes.

STATUS
  Every scan mode of the POP 4 works on a scene that does not move (firmware
  v5.3.99). Scanning with a moving scanner is only partly tested. Details:
  docs/architecture/scan-modes.md, docs/architecture/merge-and-ai.md and
  docs/HANDOFF.md in the repository.

TOOLS (command line, folder "tools")
  mode_check.exe <ip> <light> <tracking> <object> [frames]
      Runs one mode through the same code as the app and reports frames, geometry and
      tracking. light: fullfield | vcsel | hybrid | cross | single
      tracking: feature | marker | global | color     object: general | dark | ...
      Example: mode_check.exe 192.168.1.50 vcsel feature general 60
      Set MODE_CHECK_VERBOSE=1 for one line per frame.
  live_scan.exe <ip> [frames]
      Minimal Full-field capture with a flatness check.
  stream_probe.exe
      Opens any stream format and reports what arrives (for protocol work; run it
      without arguments for usage).
  merge_ply.exe <out_dir> <scan.ply> <scan.ply> ... [--whole-scene] [--reference i]
      Aligns and merges scan files without the app and writes the merged cloud,
      per-scan colours and an alignment report.
  Let the scanner tools finish by themselves; do not press Ctrl-C while they stream.

Licence: MIT or Apache-2.0 (LICENSE-MIT, LICENSE-APACHE). Third-party notices: ATTRIBUTION.md and THIRD-PARTY-LICENSES.html; embedded font licence texts are in licenses/.
