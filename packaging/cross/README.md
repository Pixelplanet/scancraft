# Windows release from Linux (`build_windows.sh`)

`build_windows.sh` builds the same release as `packaging/windows/build_release.ps1` on a Linux
machine (the agent pool), without a Windows runner:

1. `scancraft.exe` and the tools in the script's `$tools` list, cross-compiled for
   `x86_64-pc-windows-gnu` (mingw-w64, static C runtime like the MSVC build's `crt-static`).
2. The portable zip `scancraft-<version>-windows-x64.zip`, same layout as `build_release.ps1`.
3. The Inno Setup installer `ScanCraft-Setup-<version>.exe`, compiled from `packaging/windows/scancraft.iss`
   by `ISCC.exe` (Inno Setup 6.4.1) under Wine.
4. `SHA256SUMS` and `pe-checks.txt` (PE subsystem, imports, icon/version resource present).

The output goes to `$OUT` (default `~/dist-windows`), timings to `$OUT/timings.txt`.

## Why MSVC is not used

`x86_64-pc-windows-msvc` needs the Windows SDK and MSVC CRT, which `cargo-xwin` downloads from
Microsoft (`download.visualstudio.microsoft.com`). That host is blocked from the pool sandbox, so
the GNU target is used. Consequences: the exe imports only system DLLs (`msvcrt.dll`,
`KERNEL32.dll`, ...), `onnxruntime`/DirectML are loaded at run time as before, and the icon
and version resource are compiled with `windres` (`winresource` cross-compiles it).

## Prerequisites

| Need | How | Notes |
| --- | --- | --- |
| Rust `rust-toolchain.toml` (1.99.1) | `.agent-pool/setup.sh` | the script adds the `x86_64-pc-windows-gnu` target |
| mingw-w64 | `sudo apt-get install -y mingw-w64 binutils-mingw-w64` | GCC 14 posix/win32 variants; the script uses the default |
| Python 3, curl, sha256sum | base image | npm tarball check, zip (`python3 -m zipfile`) |
| Inno Setup 6 `ISCC.exe` | automatic: npm package `innosetup@6.4.1` (sha512 from the registry) | or `ISCC=/path/ISCC.exe` |
| Wine that runs 32-bit programs | Docker image `scottyhardy/docker-wine` (Wine 11, pinned by digest) | automatic when the Docker daemon works; `WINE_MODE=native` uses a host `wine` |

Debian's `wine64` on this image cannot run `ISCC.exe` (it is a 32-bit program and the wow64
runtime is missing from the package); `wine32:i386` conflicts with the DHI-pinned `libgcc-s1`.
That is why the installer step uses the container.

## Commands

```bash
# everything (cold: ~10 min; warm target dir: ~3 min)
packaging/cross/build_windows.sh

# only the zip (no Docker / Wine needed)
SKIP_INSTALLER=1 packaging/cross/build_windows.sh

# package binaries already built into $TARGET_DIR
SKIP_BUILD=1 packaging/cross/build_windows.sh

# the tests (native Linux, not part of the script)
cargo test --release --workspace -j"$(nproc)"
```

Environment: `OUT`, `TARGET_DIR` (default `~/target`, keep it between runs), `CACHE` (npm tarball
and Wine prefix, default `~/.cache/scancraft-windows`), `ISCC`, `WINE_IMAGE`, `WINE_MODE`,
`INNO_NPM_VERSION`.

## Time per step (this sandbox, 6 vCPU, 13 GB RAM, cold target dir)

See `result.md` of the trial job for the measured numbers; typical values:

| Step | Cold | Warm (same target dir) |
| --- | --- | --- |
| `rustup target add` | 2 s | 0 |
| cross build of `scancraft.exe` (thin LTO) | about 3 min after the Linux dependency build | incremental: 1–2 min (link) |
| tool examples | 1.5 min | ~15 s |
| zip | 2 s | 2 s |
| installer (Docker Wine, ISCC) | image pull + ~20 s compile | ~20 s |

Cache tips:
- Keep `CARGO_TARGET_DIR` between runs (`~/target` by default); the Windows artefacts live in
  `target/x86_64-pc-windows-gnu/`.
- `sccache` is installed at `/usr/local/bin/sccache`: `RUSTC_WRAPPER=sccache` works for the cross
  build as well; the cache dir is `SCCACHE_DIR` (default `~/.cache/sccache`).
- Keep the npm tarball and the Docker image: both are fetched only when missing.

## Checks the script does

- `pe-checks.txt`: PE machine (x86-64), subsystem (GUI), imports, `.rsrc` present, ProductName in
  the version resource.
- Not done by the script: running the exe or the installer. That was done by hand in the trial:
  see `result.md` (Wine + Vulkan for `scancraft.exe`, silent install / uninstall of the setup in
  the Wine container).

## Publishing (manual, by design)

The script leaves the files in `$OUT`. Publish as a **draft** release (never published from the
pool):

```bash
SHA=$(git rev-parse --short=7 HEAD)
gh release create "build-$SHA" --draft --target "$(git rev-parse HEAD)" --title "build-$SHA" \
   --notes "Windows build from the agent pool (not code-signed)" \
   "$OUT"/scancraft-*-windows-x64.zip "$OUT"/ScanCraft-Setup-*.exe "$OUT"/SHA256SUMS
```

The tag must not start with `v` (the `v*` tags publish releases in the GitHub workflow).
