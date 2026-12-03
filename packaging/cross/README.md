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
| Xvfb | `sudo apt-get install -y xvfb` | Inno Setup's installer exits silently without a display; the script starts its own |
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
that one prefix, because making a second one takes minutes.

## Inno Setup 6

Pinned: `INNO_VERSION=6.7.4`, SHA-256
`a549929319f9120716677c685535ca4671e4b937b5fdc87e2585f32d8eb30e8c`. The download is the file
jrsoftware.org's download page (`isdl.php`) links to for 6.7.4, a release asset of
`github.com/jrsoftware/issrc`. (`files.jrsoftware.org/is/6/` lists `innosetup-6.7.4.exe` but
returned 404 for the file itself from the pool sandbox.) The installer runs silently into the
Wine prefix (`C:\InnoSetup6.7.4\ISCC.exe`); `ISCC=` overrides it with any other Inno Setup 6.

## Commands

```bash
# Wine and its prefix once (about 10 s after the 228 MB download; the first prefix takes minutes)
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
ap start --profile large --base dev --no-local --timeout 3600 \
  --artifacts "dist/*.zip dist/*.exe dist/*.tar.gz dist/SHA256SUMS dist/build-info.txt" \
  --run '. ~/.cargo/env && (sudo apt-get update -qq; sudo apt-get install -y -qq clang lld llvm xvfb) >/dev/null && packaging/cross/setup_wine.sh && SCANCRAFT_ACCEPT_MSVC_LICENSE=1 DRY_RUN=1 OUT=$PWD/dist packaging/cross/dev_release.sh'
```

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
