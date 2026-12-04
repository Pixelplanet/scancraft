# Windows release from Linux (`build_windows.sh`)

`build_windows.sh` builds the same release as `packaging/windows/build_release.ps1` on a Linux
machine (the agent pool), without a Windows runner:

1. `scancraft.exe` and the tools in the script's `$tools` list, cross-compiled for
   `x86_64-pc-windows-msvc` (the default, `cargo-xwin`) or `x86_64-pc-windows-gnu` (`TARGET=gnu`),
   with the static C runtime (`-C target-feature=+crt-static`), like the Windows script.
2. The portable zip `scancraft-<version>-windows-x64.zip`, same layout as `build_release.ps1`.
3. The Inno Setup installer `ScanCraft-Setup-<version>.exe`, compiled from
   `packaging/windows/scancraft.iss` by `ISCC.exe` (official Inno Setup 6.7.4) under WineHQ Wine.
4. `SHA256SUMS`, `pe-checks.txt` (PE machine/subsystem, imports, icon and version resource,
   embedded git commit) and `build-info.txt` (target, commit, Inno and Wine versions).

The output goes to `$OUT` (default `~/dist-windows`), timings to `$OUT/timings.txt`.

`dev_release.sh` runs this script and the Linux tarball, then creates a **draft** GitHub release
`build-<short sha>`: one command for a dev build.

## The Microsoft licence (MSVC target)

The MSVC target needs Microsoft's Windows SDK and MSVC C runtime. `cargo-xwin` downloads them
from Microsoft (`download.visualstudio.microsoft.com`); they are covered by Microsoft's licence
(<https://go.microsoft.com/fwlink/?LinkId=2086102>), which this script must not accept for
someone else. It only downloads them when the caller says so:

```bash
SCANCRAFT_ACCEPT_MSVC_LICENSE=1 packaging/cross/build_windows.sh
```

Without that variable the script says it is falling back and builds the GNU target (mingw-w64),
which needs no Microsoft files. `TARGET=gnu` asks for GNU on purpose. The SDK/CRT stay in
`$CACHE/xwin` (631 MB), so later runs download nothing.

The SDK and CRT are requested by exact version (`XWIN_SDK_VERSION=10.0.26100`,
`XWIN_CRT_VERSION=14.44.17.14`, VS 17 channel), not as "latest", and the build checks the
versions of the cached payloads afterwards and refuses a cache filled with others (delete
`$CACHE/xwin` to fetch the pinned set). `build-info.txt` records the resolved versions.

## Prerequisites

| Need | How | Notes |
| --- | --- | --- |
| Rust `rust-toolchain.toml` (1.99.1) | `.agent-pool/setup.sh` | the script adds the target triple |
| clang / lld / llvm (MSVC) | `sudo apt-get install -y clang lld llvm` | `cargo-xwin` compiles C with `clang-cl`, links with `lld-link`; `winresource` makes the icon with `llvm-rc` |
| mingw-w64 (GNU target) | `sudo apt-get install -y mingw-w64 binutils-mingw-w64` | only for `TARGET=gnu` |
| Python 3, curl, sha256sum, binutils `strings` | base image | download checks, zip (`python3 -m zipfile`), PE checks |
| Xvfb | `sudo apt-get install -y xvfb` | Inno Setup's installer exits silently without a display; the script starts its own. The Wine prefix itself needs no display |
| libfontconfig1 (+ libfreetype6) | `sudo apt-get install -y libfontconfig1` | **Wine crashes at start without it** and floods the machine with `explorer.exe` processes (see "If Wine misbehaves"); `setup_wine.sh` checks for it first |
| `cargo-xwin` 0.24.2 | automatic: pinned GitHub release binary, SHA-256 checked | `$CACHE/cargo-xwin-0.24.2/` |
| WineHQ Wine 11.0 | `packaging/cross/setup_wine.sh` (no root) | see below |
| Inno Setup 6.7.4 | automatic: official installer from jrsoftware.org, SHA-256 checked, installed silently into the Wine prefix | or `ISCC=/path/ISCC.exe` |

## Wine

`packaging/cross/setup_wine.sh` unpacks WineHQ's Wine 11.0 (stable, `trixie` packages, pinned by
version and SHA-256) into `$CACHE/winehq` and creates its prefix once. It needs no root and
changes nothing outside `$CACHE`.

Why not Debian's Wine, and why unpack instead of `apt-get install winehq-stable`:

- `ISCC.exe` is always a 32-bit x86 program (Inno Setup's setup itself is 32-bit even in 6.7).
  Debian's `wine64` cannot run 32-bit programs.
- Wine 9+ "new WoW64" lets a 64-bit Wine run 32-bit programs, but the 32-bit Windows DLLs come
  in WineHQ's separate `wine-stable-i386` package. Installing it with apt needs the i386
  architecture, and on the agent-pool image `libgcc-s1:i386` conflicts with the DHI-pinned
  `libgcc-s1` (`Breaks: libgcc-s1 (!= 14.2.0-19)`); the downgrade apt proposes would remove
  `gcc`, `clang` and 43 more packages.
- In WoW64 mode those 32-bit DLLs are pure PE files; they do not need 32-bit Unix libraries.
  So `setup_wine.sh` unpacks `wine-stable`, `wine-stable-amd64` and `wine-stable-i386` side by
  side (the `i386-unix` directory is removed) and the 64-bit loader runs `ISCC.exe` with them.

On a normal Debian/Ubuntu machine `apt-get install winehq-stable` works as well:
`WINE_VIA_APT=1 packaging/cross/setup_wine.sh` adds the repository
(<https://dl.winehq.org/wine-builds/debian/>) after checking WineHQ's key fingerprint
`D43F640145369C51D786DDEA76F1A20FF987672F` and installs it. (On the DHI-pinned pool image that
fails with the libgcc conflict above.) Then `WINE=/usr/bin/wine` points the build at it.

The scripts pick Wine in this order: `$WINE`, `$CACHE/winehq/bin/wine`, `wine` in `PATH`.
`WINE_MODE=docker` only replaces the *run* of `ISCC.exe` with the community image
`scottyhardy/docker-wine`; installing Inno Setup into a prefix still needs a native Wine (or an
`ISCC=` path). `build-info.txt` says which mode ran.

The prefix is always `$CACHE/winehq/prefix` (`WINEPREFIX` overrides it), also when the Wine
itself came from `WINE_VIA_APT=1` and lives under `$CACHE/wine-system`; every script defaults to
that one prefix (making it takes about 10 s with the libraries below, minutes on a slow machine).

### If Wine misbehaves (bounded starts, `wine_guard.sh`)

Every start of a native Wine in these scripts (`wineboot`, `wineserver -w`, the Inno Setup
installer, `ISCC.exe`, `winepath`, the installer smoke test) runs through `wine_guarded` from
`wine_guard.sh`: a time limit (the command's own exit status is passed through; 124 = time limit,
125 = watchdog) and a watchdog that looks once a second at the Wine processes **of that
`WINEPREFIX`** and stops them when

- more than `WINE_MAX_EXPLORERS` (default 6; a healthy Wine has 1) are `explorer.exe`, or
- they hold more than `WINE_MAX_RSS_MB` (default 6000) of anonymous resident memory (`RssAnon`; the shared Wine DLLs are not counted once per
  process; a process without an `RssAnon` line, on an older kernel, counts with its resident pages
  from `statm`), or
- less than `WINE_MIN_AVAIL_MB` (default 1500) of memory is available *and* they hold more than
  `WINE_LOW_MEM_RSS_MB` (default 1500) of it. Memory used by something else (a parallel cargo
  build) never stops Wine; a memory-only trigger after the command already succeeded is no failure.

It then prints the trigger and exits with an error instead of leaving the machine at its memory
limit; the message goes to the terminal even when a caller redirects the function's output. A
"Wine process" is one whose executable file name starts with `wine` and whose environment names
the same `WINEPREFIX`; nothing else is ever signalled, wherever Wine lives (`/usr/bin/wine` of an
apt install included), and a second job's Wine in another prefix is left alone. Trailing slashes
in `WINEPREFIX` do not matter. Without a `WINEPREFIX` the watchdog is off (a message says so) and
nothing is ever killed. The scan skips processes it cannot read (it keeps working under
`set -euo pipefail`, as a normal user, and while processes exit).
Limits (seconds): `WINE_PREFIX_TIMEOUT` 240 (`wineboot` plus the wait for the 32-bit DLLs, in
one guarded command), `WINE_SETTLE_TIMEOUT` 90 (`wineserver -w`), `WINE_INNO_TIMEOUT` 300 (Inno
Setup install), `ISCC_TIMEOUT` 600. `WINE_SKIP_LIB_CHECK=1` skips the library check (testing the
guard, or a Wine that brings its own libraries).

`WINE_MODE=docker` is the exception: its `ISCC.exe` run has the `ISCC_TIMEOUT` time limit
(`timeout --kill-after=10`, `docker run --init`, the container removed by name when the limit
expires; exit 124) but **no watchdog**, because the Wine processes live inside the container.
There a status 125 is `docker run`'s own error (no daemon, image, container name), and the
installer step says so.

What a stopped or failed step leaves behind: an Inno Setup install that does not end with status 0
and `ISCC.exe` is deleted again (`C:\InnoSetup<version>` in the prefix), and only an install that
finished writes the marker `.scancraft-install-complete` there; a folder without it (from a stopped
install, or from a run before this marker existed) is installed again. A failed `winepath` or
`ISCC.exe` (any status other than 0, including 124/125) leaves no `ScanCraft-Setup-<version>.exe`
(a partly written one is deleted), so `SHA256SUMS` lists only the zip and the log says "installer NOT built". The smoke test
`test_installer_wine.sh` fails unless setup, both post-install registry checks (file-type key and
Apps entry), uninstall and the post-uninstall key check all succeed.

**Known cause: no `libfontconfig.so.1` on the host.** The unpacked Wine then crashes in its
graphics initialisation (a call through a NULL pointer, `c0000005` in
`NtUserInitializeClientPfnArrays`, right after it registered the fonts), no window station or
desktop exists, and every Wine process that needs the desktop starts `explorer.exe /desktop`
again: 478 processes and 10 GB in a minute, `wineboot` never returns. `setup_wine.sh`,
`build_windows.sh` and `test_installer_wine.sh` check for the library first (`setup_wine.sh`
before its 228 MB download, `build_windows.sh` before the SDK download and the build unless
`SKIP_INSTALLER=1` or `WINE_MODE=docker`) and say how to install it: `sudo apt-get install -y libfontconfig1 libfreetype6`. Evidence and
measurements: `docs/reports/2026-12-04-cross-build-wine.md`.

Not the cause (measured): `ulimit -n` (1048576 in the pool sandbox), a missing or present
`DISPLAY` / `WAYLAND_DISPLAY`, Xvfb.

## Inno Setup 6

Pinned: `INNO_VERSION=6.7.4`, SHA-256
`a549929319f9120716677c685535ca4671e4b937b5fdc87e2585f32d8eb30e8c`. The download is the file
jrsoftware.org's download page (`isdl.php`) links to for 6.7.4, a release asset of
`github.com/jrsoftware/issrc`. (`files.jrsoftware.org/is/6/` lists `innosetup-6.7.4.exe` but
returned 404 for the file itself from the pool sandbox.) The installer runs silently into the
Wine prefix (`C:\InnoSetup6.7.4\ISCC.exe`); `ISCC=` overrides it with any other Inno Setup 6.

## Commands

```bash
# Wine and its prefix once (about 20 s including the 228 MB download); needs libfontconfig1
packaging/cross/setup_wine.sh

# everything, MSVC (cold: see timings below; warm ~1-2 min)
SCANCRAFT_ACCEPT_MSVC_LICENSE=1 packaging/cross/build_windows.sh

# GNU target (no Microsoft files)
TARGET=gnu packaging/cross/build_windows.sh

# only the zip (no Wine needed)
SKIP_INSTALLER=1 packaging/cross/build_windows.sh

# package binaries already built into $TARGET_DIR
SKIP_BUILD=1 packaging/cross/build_windows.sh

# one command for a dev build: Windows zip + installer, Linux tar.gz, draft release
SCANCRAFT_ACCEPT_MSVC_LICENSE=1 packaging/cross/dev_release.sh
DRY_RUN=1 SCANCRAFT_ACCEPT_MSVC_LICENSE=1 packaging/cross/dev_release.sh   # no release

# the installer smoke test (silent install, file types, Apps entry, uninstall)
packaging/cross/test_installer_wine.sh "$OUT/ScanCraft-Setup-0.3.0.exe"

# the tests (native Linux, not part of the script)
cargo test --release --workspace -j"$(nproc)"
```

Environment: `OUT`, `TARGET_DIR` (default `~/target`, keep it between runs), `CACHE` (default
`~/.cache/scancraft-windows`), `TARGET` (`msvc`/`gnu`), `SCANCRAFT_ACCEPT_MSVC_LICENSE`, `ISCC`,
`WINE`, `WINEPREFIX`, `WINE_MODE` (`auto`/`native`/`docker`), `WINE_IMAGE`, `INNO_VERSION`,
`CARGO_XWIN_VERSION`, `XWIN_VERSION`, `XWIN_SDK_VERSION`, `XWIN_CRT_VERSION`, `XWIN_CACHE_DIR`,
`DRY_RUN`, `TAG`, `SKIP_BUILD`, `SKIP_INSTALLER`. `dev_release.sh` refuses `SKIP_BUILD` and
`SKIP_INSTALLER`: a dev release must build everything it publishes.

## Time per step

Measured on a 6 vCPU, 13 GB agent-pool sandbox; see `docs/reports/2026-12-03-msvc-cross-build.md`
for the cold and warm runs.

| Step | Cold | Warm (same target dir) |
| --- | --- | --- |
| `setup_wine.sh` (incl. 228 MB download) | 10 s | 10 s |
| `cargo-xwin` download | 3 s | 0 |
| `xwin cache xwin` (CRT + SDK, 631 MB) | 6 min 07 s | 0 |
| cross build of the app and four tools | 218 s | a few seconds (nothing recompiled) |
| zip | 2 s | 2 s |
| installer (ISCC under Wine) | 10 s | 10 s |
| checks | <1 s | <1 s |

`RUSTC_WRAPPER=sccache` was active in these measurements; a truly cold compile is longer.

Measured on 2026-12-04 in a pool sandbox (6 CPU, 14 GB, no swap; `dev_release.sh` with
`DRY_RUN=1` after `setup_wine.sh`; details and logs in `docs/reports/2026-12-04-cross-build-wine.md`).
"Fresh" means the Wine tree, the xwin SDK cache, the Inno download and the target dir were deleted
first. The compile columns differ in `sccache`, which is a remote cache in this pool:

| Step | Fresh, sccache **cold** (`SCCACHE_RECACHE=1`; final run, clean tree at `a1631bd`) | Fresh, sccache **warm** (run 3) | Everything cached |
| --- | --- | --- | --- |
| `setup_wine.sh` (228 MB download + prefix; the prefix alone takes about 11 s) | 16 s | 18-20 s | 18 s |
| `xwin` SDK/CRT step (631 MB; the network is idle for most of it, `cargo-xwin` uses about two cores: CPU-bound unpack, not network-bound) | 7 min | 8 min 24 s-8 min 35 s | 0 |
| Windows cross build, app and tools | 2 min 22 s for the app after the SDK step (960 sccache requests, 833 misses) | 2-3 min after the SDK step | 3 s; 65-71 s when `.git/index` was rewritten since the last build (commit, checkout, or the build script's own `git status`: the app crate's build script watches it and the app relinks; confirmed with `touch .git/index`) |
| Inno Setup install + `ISCC.exe` | 10 s | 17-19 s | 17 s |
| Linux tarball | 210 s, hidden inside the SDK step because `dev_release.sh` starts it beside the Windows build | 98-117 s | 2 s |
| whole `dev_release.sh` | 10 min 58 s | 10 min 54 s (run 3, dirty tree at `20da21b`; run 1 took 13 min 44 s with the tarball after it) | 1 min 35 s |

Peak memory of the final run (sampler, once per 5 s): 4.3 GB used in the Windows compile (cold
sccache: cargo and rustc), 2.9 GB while the Linux and Windows builds overlap, Wine steps at most
0.8 GB; at least 9.8 GB stayed available.

The runs have **not** been repeated at one commit with identical inputs, so the run-to-run spread
is not known; the table shows what each run measured.

Cache tips:
- Keep `CARGO_TARGET_DIR` between runs (`~/target` by default); the Windows artefacts live in
  `target/x86_64-pc-windows-msvc/`.
- `sccache` is installed at `/usr/local/bin/sccache`: `RUSTC_WRAPPER=sccache` works for the cross
  build as well; the cache dir is `SCCACHE_DIR` (default `~/.cache/sccache`).
- Keep `$CACHE/xwin` (631 MB, the MSVC SDK/CRT), the Inno Setup installer and the Wine tree: all
  are fetched only when missing.

## Checks the script does

- `pe-checks.txt`: PE machine (x86-64), subsystem (GUI), imports (no `VCRUNTIME`/`MSVCP`/
  `api-ms-win-crt-*` with the static runtime), `.rsrc` present, ProductName in the version
  resource, every frame of `packaging/icons/scancraft.ico` present as an `RT_ICON` resource, and
  the full git commit hash embedded in the exe.
- Any `WARNING` (a missing or wrong item, or a checker that could not run) makes
  `build_windows.sh` exit non-zero after writing the report, and `dev_release.sh` refuses to
  create a release. The checks need `strings` and `llvm-readobj`.
- Not done by the script: running `scancraft.exe` or the installer under Wine. Both are in the
  report; `test_installer_wine.sh` does the installer.

## Dev build as a pool script step

A dev build of `dev` can run as a plain script step on the agent pool: no model is used, and the
files stay on the pool server (`ap artifacts <id>` fetches them):

```
ap start --profile medium --base dev --no-local --timeout 3600 \
  --artifacts "dist/*.zip dist/*.exe dist/*.tar.gz dist/SHA256SUMS dist/build-info.txt dist/pe-checks.txt dist/timings.txt dist/dev-timings.txt dist/linux-build.log" \
  --run '. ~/.cargo/env && (sudo apt-get update -qq; sudo apt-get install -y -qq clang lld llvm xvfb libfontconfig1) >/dev/null && packaging/cross/setup_wine.sh && SCANCRAFT_ACCEPT_MSVC_LICENSE=1 DRY_RUN=1 OUT=$PWD/dist packaging/cross/dev_release.sh'
```

- Sandbox size, measured 2026-12-04 (build alone, no tests): `medium` (4 CPU / 8 GB) takes
  13 min with the pool's compile cache (peak 1.6 GB) and 14 min without it (peak 3.9 GB).
  `small` (2 CPU / 4 GB) also works: 16 min with the cache (1.2 GB), 20 min without (2.2 GB).
  `large` is no faster with the cache: about 6 min of the Windows step is cargo-xwin fetching
  and unpacking the MSVC SDK and CRT, which a fresh sandbox does every time. Peak memory grows
  with the CPU count (more rustc at once), not with the build.
- `libfontconfig1` is not optional: without it Wine crashes and fills the machine with
  `explorer.exe` processes (the scripts stop it after seconds with a message, but nothing builds).
  The other packages: `clang lld llvm` (MSVC cross compile, icon resource), `xvfb` (the Inno Setup
  installer needs a display).
- `setup_wine.sh` comes first because the installer needs Wine and a fresh sandbox has none.
  Without it `build_windows.sh` builds no installer, and `dev_release.sh` stops with "missing
  ...exe" (also with `DRY_RUN=1`).
- `DRY_RUN=1` builds and summarises but creates **no GitHub release** (`dev_release.sh`).
- Set `SCANCRAFT_ACCEPT_MSVC_LICENSE=1` only if you accept Microsoft's licence terms for the MSVC
  CRT and Windows SDK yourself (see above). The project owner has, for the agent pool's builds.

## Publishing

`dev_release.sh` creates a **draft** release only; nobody has to publish it. The tag must not
start with `v` (the `v*` tags publish releases in the GitHub workflow), and the script refuses
one.
