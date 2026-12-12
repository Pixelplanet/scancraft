# Installing and starting ScanCraft

What the installer does, the ways to start the program, and where it keeps its files.

## Installer and portable zip (Windows x64)

From the [Releases page](https://github.com/Pixelplanet/scancraft/releases), either

- `ScanCraft-Setup-<version>.exe`: a classic installer. Choose the folder, install for yourself
  (default, no administrator rights, `%LOCALAPPDATA%\Programs\ScanCraft`) or for all users
  (Program Files), the Start menu folder, a desktop shortcut and the file types. Uninstall under
  *Settings → Apps*; projects, recordings and settings are kept. It replaces an install made by
  the 0.3.0 setup. The program is not code-signed, so Windows may ask for confirmation
  (*More info → Run anyway*); or
- the portable zip: unpack it anywhere and start `scancraft.exe`.

The zip also contains the command-line check tools (`mode_check.exe`, `stream_probe.exe`,
`live_scan.exe`); see [HANDOFF.md](../HANDOFF.md) §4.

## Ways to start

| Command | What it does |
| --- | --- |
| `scancraft.exe` | Start, then *Connect → Find Scanners*. |
| `scancraft.exe --connect <scanner ip>` | Connect to a known Wi-Fi address at start. |
| `scancraft.exe --mock` | A built-in simulated scanner, to try the app without hardware. |
| `scancraft.exe --demo-project <folder>` | Write a small project with two synthetic passes to `<folder>`. |
| `scancraft.exe <project file, bundle or folder>` | Open a project; see below. |
| `scancraft.exe --new-instance …` | Start a second app even though one is running. |
| `scancraft.exe --replay-pass <project> <pass id> [--all-frames] [--out <folder>]` | Replay a recorded pass headless and print how it compares with the live run; `--out` writes the replayed poses (CSV) and points (PLY). |

**Opening projects.** Double-click a project file (`<name>.scancraft`, in the project folder) or a
bundle (`<name>.scancraftz`, the whole project in one file); the installer registers both. While
ScanCraft runs, the project opens as a new tab there; a second app is never started, because only
one program may use the scanner. `scancraft.exe <path>` does the same (options such as `--mock` or
`--connect` are then not applied, and the running app says so).

**Shared folders.** A project open on another PC can be opened read-only, or taken over after a
warning naming that PC. A save over a version someone else saved asks first (Save Anyway /
Save As…).

**Recording raw streams.** By default every pass of a real scanner keeps its raw recording inside the
project (the setting is in the Save Project card).
The Start menu shortcut *ScanCraft (record raw streams)* (`ScanCraft (record).bat`) additionally
writes the raw stream of every scan whose project does not record it itself to
`%LOCALAPPDATA%\ScanCraft\recordings`, for later analysis. These files are large (up to several
MB per second). Set `SCANCRAFT_RECORD_DIR` to record elsewhere.

**Console output.** The command-line modes (`--replay-pass`, `--demo-project`) print into the
terminal they were started from, although the program opens no console window of its own.

## Where ScanCraft keeps its files

| What | Where |
| --- | --- |
| Log files | `%LOCALAPPDATA%\ScanCraft\logs` |
| Settings | `%LOCALAPPDATA%\ScanCraft\settings.json` |
| AI models (after *Install AI Models…*) | `%LOCALAPPDATA%\ScanCraft\ai` |
| Raw recordings of the record shortcut | `%LOCALAPPDATA%\ScanCraft\recordings` |

Log files contain the scanner's serial number, its network address and full folder paths (usually
with your Windows user name). Remove those before you attach a log to a public issue.
