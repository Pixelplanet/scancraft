# Contributing to ScanCraft

Thank you for wanting to help. ScanCraft is young: one scanner is supported, the core works, and
much of the remaining work is testing on real hardware and real objects. Right now, most of the
useful help is not code.

## What helps most right now

In order of how much it moves the project forward today:

### 1. Scan reports from POP 4 owners

The scan modes work on our scanner and our objects. Whether they work on yours is the biggest open
question. The most useful reports are for what has not been scanned handheld yet (see the table in
the [README](README.md#what-works)):
- **Single Line**, **Hybrid HD** and **VCSEL Rapid**;
- **Feature** and **Color** tracking;
- the **Global Marker** workflow;
- any mode over **Wi-Fi** on the current firmware.

Reports that say "it worked" are as useful as reports that say it did not.

**A useful 15-minute test:**
1. In Scan Setup, pick a mode marked *Handheld untested*, for example Hybrid HD + Feature.
2. Pick an object about 10–30 cm in size with a clear 3D shape: a shoe, a toy figure, a rock.
3. Scan it in one handheld pass around it, then save the project.
4. Report whether tracking held, how often it said *Tracking lost*, and how the result looks after
   *Mesh → Reconstruct*.
5. Keep the project folder: it holds the recording.

Open an issue with the **Scan report** template. Include:

- **The ScanCraft build.** For a release, its name, e.g. "ScanCraft 0.3.0 test build
  2026-12-01". For a build from source, the commit (`git rev-parse --short HEAD`). Every pass also
  shows it under *Software* in its capture details. The window title shows only the version
  number, which is the same for many builds.
- **The scanner's firmware** (Connect stage, scanner details) and the connection: USB or Wi-Fi.
- **The mode:** scan mode, tracking, object preset.
- **The scan:** the object (a photo helps), its size and surface, the light in the room, and
  whether it was handheld or on a turntable.
- **What happened:** what you expected and what you saw, for example tracking lost, too few
  points, a wrong shape or a hang.
- **Screenshots** of the 3D view and the status bar.

**A recording makes a report far more useful.** By default every pass of a real scanner keeps its
raw streams in the project folder (`pass-<id>/raw.bin`, `capture.json`). We can replay such a pass
exactly and see what the tracker saw. Passes captured with the live AI mask cannot be replayed
exactly. Recordings are large and show your object and your room, so do not attach them to a
public issue: say in the issue that you have one, and we will agree on a way to share it.

#### What not to post publicly

- **Log files** (`%LOCALAPPDATA%\ScanCraft\logs`) contain the scanner's serial number, its network
  address and full folder paths, which usually include your Windows user name. Remove those
  before you share log lines.
- **The scanner details panel** on the Connect stage shows the serial number. Keep it out of
  screenshots, or blur it.
- **Project folders and bundles** contain the recordings (IR and colour images) and your project
  notes. Close the project before you zip a folder, because an open project's lock file names your
  computer. In a bundle, the contents filter can leave the recordings out. The project files
  themselves store only a keyed hash of the serial number.

#### If the scanner stops answering

- Never unplug the scanner or end ScanCraft from the Task Manager while it streams.
- Press *Stop* (or *Disconnect*) and wait about ten seconds: the stop sequence still runs in the
  background.
- Then use *Restart Scanner* (Connect stage → *Scanner Wi-Fi*). The scanner is back in about
  40 seconds.
- Power-cycle it only if that does not help.
- If the laser lines stay on after ScanCraft crashed, start and stop any mode once, or restart the
  scanner.

Then tell us what you did just before it stopped.

### 2. Owners of other scanners

- **Without writing code:** export a scan from your scanner's own software as PLY, OBJ or STL and
  bring it in with *Import Scan* (top bar). Tell us how Clean, Align and Mesh handle it, and which
  formats your software exports.
- **With a live driver:** [docs/guides/adding-a-scanner.md](docs/guides/adding-a-scanner.md) walks
  through it phase by phase. It comes with a checklist, a template driver crate and a conformance
  kit, and is written to be used together with an AI coding agent. Open a **New scanner** issue
  first, so we can help and so two people do not do the same work.
  - Only analyse hardware and software that you own or may examine.
  - Never publish vendor binaries, firmware, or captures with personal data.

### 3. Test objects and reference scans

The algorithms are measured on synthetic scenes with exact truth and on three published real test
sets ([testdata/README.md](testdata/README.md)): Revo Scan scans of two parts, and ScanCraft's own
USB recordings of three scan modes. More real data would help a lot:

- objects for testing **Feature tracking**. Good ones have lots of shape and no symmetry; hard
  ones are plain bowls and plates.
- objects for testing **Color tracking**. Good ones are printed boxes and labelled bottles; hard
  ones are boxes of one colour.

  See [docs/open-issues.md](docs/open-issues.md) §4.11 for both lists.
- the same object scanned in several modes, ideally with a laser + marker scan as ground truth.

Data you offer must be yours to share publicly. Test sets are published as release assets, never
committed to git.

### 4. Code

Good places to start (the current open list is in [docs/STATUS.md](docs/STATUS.md)):

| Area | Examples of open work | Where |
| --- | --- | --- |
| Meshing | thin rims, small holes through thin walls, filling the spots where marker stickers were | `crates/scancraft-mesh` |
| Tracking | keeping track when scanning handheld in the modes whose depth is computed on the PC (Cross Lines, Single Line, Hybrid HD, VCSEL); turntable scanning with one marker group on the turntable and one on the table | `crates/scancraft-slam`, `-markers`, `-pipeline` |
| Platforms | testing on Linux, a macOS build, USB outside Windows | `packaging/`, `crates/scancraft-driver-revopoint/src/usb` |
| UI | wording, layout at small window sizes, accessibility | `apps/scancraft`, `crates/scancraft-ui` |
| Evaluation | more synthetic scenes, measures that match what users see | `crates/scancraft-synth`, `tools/eval` |

Please open an issue before a large change, so we can agree on the approach.

## Sending code

1. Fork the repository and branch from **`dev`**, not `main`. `dev` collects finished, reviewed
   work; `main` receives `dev` after a tested build.
2. Build and test what you touched (`cargo test --release -p <crate>`). Run
   `cargo test --release --workspace` once before you open the pull request. Do this while no
   program is streaming from a scanner, because one test searches for a POP 4. No test may *need*
   a scanner. Tests that need real data or a GPU are `#[ignore]`d, with a comment saying what they
   need.
3. Open a pull request against `dev`. Say what changed, why, and how you checked it. For UI
   changes, add a screenshot. The simulator (`--mock`) and the `--auto` script steps make
   repeatable ones.

Conventions that keep the project consistent:

- **Claims need evidence.** For protocol facts: a capture, a log line or a file offset. Say what is
  measured and what is a hypothesis.
- **Numbers go into the pull request.** For a measured change, put the before/after numbers and
  how you got them in the PR description: on the synthetic scenes, and where possible on the real
  test sets. Bigger investigations get a report in `docs/reports/`. The maintainers update the
  status documents when merging.
- **UI text** follows [docs/architecture/ui-wording.md](docs/architecture/ui-wording.md). Buttons
  and dialogs use the kit in `crates/scancraft-ui/src/kit`.
- **No personal data in commits:** no serial numbers, user names, e-mail addresses, Wi-Fi
  settings or raw captures. Test data goes into a release asset, not git.
- **Scanner safety.** One program talks to the scanner at a time, streams end through stop, and a
  process that is streaming is never killed. The rules and the reasons for them are in
  [docs/HANDOFF.md](docs/HANDOFF.md) §3.

### Working with AI coding agents

Much of ScanCraft was written with AI coding agents, and you are welcome to use one.
[AGENTS.md](AGENTS.md) is written for the maintainer's own agents. Its rules on evidence, personal
data, test data and scanner safety apply to everyone. Tell your agent to **ignore** these parts of
it:
- its commit author;
- the `E:\Claude` paths;
- the agent pool;
- the branch-pushing steps.

Commit as yourself, push to your fork, and open a pull request against `dev`. Point the agent at
[docs/HANDOFF.md](docs/HANDOFF.md) for where things stand. You stay responsible for what you
submit: read the diff and run the tests.

## Licence of contributions

ScanCraft is licensed under MIT or Apache-2.0, at your option. Unless you explicitly state
otherwise, any contribution intentionally submitted for inclusion in the work by you, as defined
in the Apache-2.0 license, shall be dual licensed as above, without any additional terms or
conditions.

Only submit work you have the right to submit. Do not submit code, data or files copied,
translated or decompiled from vendor software or firmware. Describe the behaviour you observed,
with evidence, and implement it yourself.
