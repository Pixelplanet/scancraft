# Contributing to ScanCraft

ScanCraft is open 3D scanning software written in Rust: it captures from a scanner, tracks,
aligns, cleans up, meshes and exports. The first supported scanner is the Revopoint POP 4. You do
not need a scanner to help: there is a simulated one, a set of synthetic scenes with known truth,
and published real scans.

Welcome help: bug reports, fixes, file formats, meshing and alignment on the published data,
evaluation tools, Linux and macOS, documentation, accessibility, and drivers for other scanners.

## Pick a task

- Issues labelled **help wanted** are described so that you can start without asking. **Good first
  issue** marks the small ones. Each says what data it needs and what "done" means.
- Comment on the issue before you start, so that two people do not do the same work. If you stop,
  say so; that is fine.
- For something without an issue, open one first if it is more than a small fix. A short "I would
  like to change X because Y" is enough. Some areas are being rewritten, and we can tell you.
- [docs/STATUS.md](docs/STATUS.md) and [docs/open-issues.md](docs/open-issues.md) list what is open
  in detail. Check there or ask, because some items are already in work.

## Set up

You need [Rust](https://rustup.rs) and Git. The toolchain version is pinned in
`rust-toolchain.toml`; rustup installs it on the first `cargo` call.

- **Windows:** the MSVC toolchain, with the Visual Studio C++ build tools.
- **Linux** (checked on Debian 13): `sudo apt-get install build-essential pkg-config git curl`.
  Running the app also needs a Vulkan or OpenGL driver.
- **macOS:** not tried yet.

Fork the repository on GitHub, then:

```bash
git clone https://github.com/<your-account>/scancraft.git
cd scancraft
git remote add upstream https://github.com/Pixelplanet/scancraft.git
git fetch upstream
git switch -c my-change upstream/dev
```

Run the app with the simulated scanner:

```bash
cargo run --release -p scancraft -- --mock
```

Build and test single crates while you work (`-p scancraft-io`). `--workspace` also builds the
Gaussian-splat trainer, which takes much longer. A full build needs several GB; set
`CARGO_TARGET_DIR` to a drive with room if yours is small.

Where things are: the table "Repository layout" in the [README](README.md), and
[docs/README.md](docs/README.md) for the documents. Many documents are dated lab notes and mention
folders of the original development PC; use a folder of your own there.

## Tests

Run the tests of what you touched, not everything:

| You changed | Run |
| --- | --- |
| Files, import, export | `cargo test --release -p scancraft-io` |
| Alignment | `cargo test --release -p scancraft-align`, and the real scans (below) |
| Meshing, clean-up | `cargo test --release -p scancraft-mesh -p scancraft-fusion`, and an evaluation run (below) |
| Tracking, markers, colour | `cargo test --release -p scancraft-slam -p scancraft-pipeline -p scancraft-markers -p scancraft-color`, and the [tracking benchmark](tools/eval/TRACKING.md) |
| Driver interface | `cargo test --release -p scancraft-driver -p scancraft-driver-template` |
| POP 4 driver | `cargo test --release -p scancraft-driver-revopoint` |
| Shared widgets | `cargo test --release -p scancraft-ui` |
| The app | `cargo test --release -p scancraft <part of a test name>` |

The whole app suite runs simulated captures in real time and fails on an overloaded machine. Limit
it: `cargo test --release -p scancraft -- --test-threads 12`, or fewer on a small machine. If a
test fails there, run it alone before you look for a bug.

No normal test needs a scanner. Tests that do, or that need downloaded data, are ignored by default.

**Pull requests are not built or tested automatically at the moment.** Please run the tests
yourself and paste the commands and results into the pull request.

## Test data

**Published real scans** are GitHub release assets, not files in Git:

| Set | Content | Size |
| --- | --- | --- |
| `revo-shell-v1` | Three scans of a thin plastic shell: one outside, two inside | 47 MB |
| `revo-scraper-v1` | Three scans of an ice scraper on a marker turntable | 33 MB |
| `usb-pop4-v1` | Three raw POP 4 recordings (Cross Lines, Single Line, VCSEL) for replay tests | 351 MB |

```bash
tools/testdata/fetch.sh --list
tools/testdata/fetch.sh --dest ~/scancraft-testdata revo-shell-v1
```

On Windows run it in Git Bash. It prints the variable to set. The commands of each test and tool
are in [testdata/README.md](testdata/README.md).

**Synthetic scenes** are generated, with the exact truth beside them (a few hundred MB, some
minutes):

```bash
cargo run --release -p scancraft-synth --example synth_scenes -- --list
cargo run --release -p scancraft-synth --example synth_scenes -- <scene folder>
cargo run --release -p scancraft-synth --example synth_eval -- <scene folder> <result folder> <part of a scene name> --truth-isolation --no-align
```

`tools/eval/run.sh` runs a whole evaluation and `tools/eval/compare.py` shows what differs between
two runs: [tools/eval/README.md](tools/eval/README.md).

**Never commit recordings, scans, captures or evaluation output.** If a change needs a recording
that is not published, say so in the issue.

## Make the change

- Branch from `dev` and open the pull request against `dev`. `main` holds tested releases.
- One topic per pull request. Leave unrelated clean-up out.
- Add a test that fails without your change. If that is not possible, say why.
- **Tracking, alignment and meshing:** give numbers before and after, on the published or
  synthetic data, including what got worse. A picture alone is not enough.
- **User interface:** add a screenshot, and follow the wording and button rules in
  [docs/architecture/ui-wording.md](docs/architecture/ui-wording.md). Use the shared widgets in
  `crates/scancraft-ui/src/kit`.
- **Formatting:** do not run `cargo fmt` on existing files. The code is not in rustfmt's format, and
  your change would disappear in the difference. Match the code around yours.
- **Dependencies:** add one only when it saves real work. Its licence must be on the list in
  `deny.toml`.
- **Python scripts:** `.gitignore` leaves out `*.py` outside the folders listed there. Add a line
  for a new folder, or your script will be missing from the commit.
- Update the documents that describe what you changed.

[AGENTS.md](AGENTS.md) has the working rules for the maintainers' own agents. The rules on private
data and scanner safety hold for everyone. You do not need its worktree setup or its session log.

## Licence

ScanCraft is licensed under MIT or Apache-2.0, at the user's option. By contributing you agree that
your contribution is under the same two licences.

- Do not copy in GPL, AGPL or proprietary code, and do not translate it line by line either.
- Do not add decompiled vendor code, vendor binaries or firmware.
- Ideas, papers, and your own measurements of hardware you own are fine. Name the source.
- Code taken from a project with a compatible licence needs an entry in
  [apps/scancraft/ATTRIBUTION.md](apps/scancraft/ATTRIBUTION.md).
- A claim about how a scanner behaves needs evidence, for example a capture frame number, a file
  offset or a measurement. Say which parts are guesses.

## Private data

This repository is public. Keep these out of commits, issues, pull requests and screenshots:

- **Serial numbers.** Write `D00000000B0S00E1B` or `<serial>` instead.
- **Wi-Fi names and passwords**, network addresses, user names, e-mail addresses.
- **App logs as they are.** They contain the scanner's serial number, and they can contain folder
  names with your user name. Logs are in `%LOCALAPPDATA%\ScanCraft\logs` on Windows and
  `~/.local/share/ScanCraft/logs` on Linux. Copy only the lines that matter, and use your editor's
  Replace to blank the serial, your user name and any network name.
- **Recordings and projects.** ScanCraft replaces the serial number in the files it saves with a
  project, but the images can show your room or people, and a USB capture made with another tool
  holds the serial. Ask in the issue before you upload one.

## If you have a scanner

Read [docs/HANDOFF.md, section 3](docs/HANDOFF.md#3-rules-for-talking-to-the-scanner) before you run
any tool against a POP 4. The most important rules: one program at a time talks to the scanner, and
never kill a program while it streams. Breaking them can hang the scanner until it is restarted.
Lasers and infrared projectors switch on in some modes: do not look into them.

To add another scanner, start with [docs/guides/adding-a-scanner.md](docs/guides/adding-a-scanner.md).

## AI assistants

Contributions made with AI help are welcome; much of ScanCraft is written that way. Say so in the
pull request. You must have read and understood the change, run the tests yourself, and be able to
answer questions about it. Do not paste numbers or test results that you did not see.

## Review

A maintainer reads the change, may run it on real scans or on a scanner, and may ask for a test,
numbers or a smaller pull request. Real scans sometimes show a problem that the synthetic ones do
not; then we describe it as well as we can. ScanCraft is a small project, so there is no fixed time
for an answer, and not every change will be merged. Asking first in an issue is the best way to
avoid wasted work.
