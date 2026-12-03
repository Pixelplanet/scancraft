# MSVC cross-build, official Inno Setup and WineHQ Wine for the pool's Windows dev builds

Branch `agent/j-20261203-083140-1089`, 2026-12-03. Scope: `packaging/cross/*` and this report.
No app or library code was changed; `apps/scancraft/build.rs` and `Cargo.toml` needed no change
(`winresource` already calls `llvm-rc` for a Windows target on a Linux host, so the icon and the
version resource are in the MSVC exe — verified below).

## What changed

- **`build_windows.sh` builds `x86_64-pc-windows-msvc` by default** with `cargo-xwin` 0.24.2
  (pinned GitHub release binary, SHA-256 checked, cached in `$CACHE`), `clang-cl` / `lld-link` /
  LLVM's `llvm-rc` from apt, and `-C target-feature=+crt-static` like `build_release.ps1`.
  The SDK/CRT are requested by exact version and the cached versions are checked after the
  build. `TARGET=gnu` keeps the old mingw path.
- **Microsoft licence opt-in.** The Windows SDK/CRT are downloaded from Microsoft only when the
  caller sets `SCANCRAFT_ACCEPT_MSVC_LICENSE=1`; otherwise the script says why and builds the GNU
  target. The public script never accepts the licence for a caller.
- **Official Inno Setup 6.7.4** (pinned version and SHA-256) from the download jrsoftware.org's
  page links to, installed silently into the Wine prefix; the npm package path is gone, `ISCC=`
  still overrides.
- **WineHQ Wine 11.0** instead of the community Docker image: `packaging/cross/setup_wine.sh`
  unpacks the pinned `dl.winehq.org` stable packages into `$CACHE/winehq` without root. The Docker
  image only remains behind `WINE_MODE=docker`, as a last resort for *running* `ISCC.exe`
  (installing Inno Setup itself needs a native Wine or an `ISCC=` path); `build-info.txt` records
  the mode. `test_installer_wine.sh` uses the same native Wine and the same prefix.
- **`dev_release.sh`**: Windows zip + installer, Linux tar.gz, one `SHA256SUMS`, and a **draft**
  GitHub release `build-<short sha>`; refuses `v*` tags, never publishes, prints the release URL
  and `timings.txt`. It deletes the previous artefacts before building, refuses a tag or release
  name that already exists and a commit GitHub does not have (before the build), and refuses to
  publish when `pe-checks.txt` has a `WARNING`.

## Paths that ran

| Question | Answer |
| --- | --- |
| Windows target | `x86_64-pc-windows-msvc`, static CRT |
| MSVC toolchain | `cargo-xwin` 0.24.2 (release binary), clang 19, `lld-link`, `llvm-rc` |
| Windows SDK / CRT | `xwin` 17 (VS 2022), pinned SDK `10.0.26100` and CRT `14.44.17.14`, 631 MB in `$CACHE/xwin`, downloaded once |
| Inno Setup | 6.7.4, official installer, `C:\InnoSetup6.7.4\ISCC.exe` in the Wine prefix |
| Wine | WineHQ **11.0** stable (`winehq-stable` 11.0.0.0~trixie-1), native (no Docker) |
| Installer smoke test | native WineHQ 11.0, same prefix |

### How WineHQ runs a 32-bit `ISCC.exe` without i386 libraries

`ISCC.exe` is a 32-bit x86 program (Inno Setup's own setup is still 32-bit in 6.7). WineHQ's
amd64 package carries the WoW64 loader but the 32-bit Windows DLLs are in the separate i386
package. Installing that package with apt needs the i386 architecture, and on the agent-pool
image `libgcc-s1:i386` conflicts with the DHI-pinned `libgcc-s1`:

```
libgcc-s1:i386 Breaks libgcc-s1 (!= 14.2.0-19)
libgcc-s1:amd64 = 14.2.0-19+deb13u0+dhi9 is selected
→ apt proposes removing gcc, clang, libstdc++-14-dev and 42 more packages
```

(Confirmed with `apt-get install winehq-stable` after `dpkg --add-architecture i386`; the same
through `WINE_VIA_APT=1 setup_wine.sh` exits 100 with the solver showing this chain.) In WoW64
mode the 32-bit DLLs are pure PE files and do not need 32-bit Unix libraries, so `setup_wine.sh`
unpacks `wine-stable`, `wine-stable-amd64` and `wine-stable-i386` side by side into
`$CACHE/winehq` (dropping `i386-unix`) and the 64-bit loader runs `ISCC.exe`. The packages are
pinned by version (`11.0.0.0~trixie-1`) and SHA-256. The alternative path `WINE_VIA_APT=1` adds
the `dl.winehq.org` repository after checking the key fingerprint
`D43F640145369C51D786DDEA76F1A20FF987672F` (verified: the check prints the fingerprint and
refuses on a mismatch), then installs `winehq-stable` with apt — that works on machines without
the DHI pin.

Also needed: an X display. With `DISPLAY` unset the Inno Setup installer exits immediately and
creates nothing even with `/VERYSILENT`; `build_windows.sh` starts a private `Xvfb` for it.

## Reachability (checked 2026-12-03 from the pool sandbox)

| Host / URL | Result |
| --- | --- |
| `download.visualstudio.microsoft.com` | reachable; `xwin` pulled the CRT + SDK (631 MB) in 6 min 06 s |
| `aka.ms/vs/17/release/channel` | 200 |
| `jrsoftware.org/isdl.php` (download page) | 200 |
| `files.jrsoftware.org/is/6/` (listing) | 200, lists `innosetup-6.7.4.exe` |
| `files.jrsoftware.org/is/6/innosetup-6.7.4.exe` | **404**, also with a browser User-Agent |
| `jrsoftware.org/download.php/is.exe` | **404** |
| `github.com/jrsoftware/issrc/releases/download/is-6_7_4/innosetup-6.7.4.exe` | 200 — this is the link jrsoftware.org's page uses |
| `dl.winehq.org/wine-builds/debian/dists/trixie/{InRelease,Packages}` | 200 (amd64 and i386) |
| `github.com/rust-cross/cargo-xwin/.../cargo-xwin-v0.24.2.x86_64-unknown-linux-musl.tar.gz` | 200, SHA-256 equals the published `.sha256` |

## Checks and measurements

`pe-checks.txt` of the MSVC build:

- `coff-x86-64` (llvm-objdump; the mingw objdump calls the same file `pei-x86-64`),
  subsystem `00000002` (Windows GUI).
- Imports only system DLLs (`kernel32`, `user32`, `dxgi`, `dwmapi`, `ws2_32`,
  `api-ms-win-core-synch-l1-2-0`, …); **no** `VCRUNTIME*.dll`, `MSVCP*.dll` or
  `api-ms-win-crt-*` — the static CRT is in.
- `.rsrc` present; version resource with ProductName/FileDescription `ScanCraft`.
- Icon: 7 frames in `packaging/icons/scancraft.ico` (16/24/32/48/64/128/256 px), 7 `RT_ICON`
  resources in the exe with the same byte sizes. Also true for the GNU exe.
- The full git commit is found by `grep -a` in the exe (`a366e1c3…` in the first build,
  `cdf6ecdd…` in the first released one, `fffda029…` in the current one).

Any missing or wrong item (including a checker that cannot run) is a `WARNING` and a non-zero
exit: `pe_checks` returns the failure, `build_windows.sh` writes `pe-checks.txt` and
`build-info.txt` and then exits 1, and `dev_release.sh` refuses to create a release if the file
contains `WARNING`. Checked with the GNU exe from an older commit: the commit check failed,
`pe_checks` returned 1 and the script exited non-zero. The checks need `strings` and
`llvm-readobj`.

Running it:

- `scancraft.exe --mock` under WineHQ 11.0 with `WGPU_BACKEND=vulkan` stayed up the full 60 s
  (killed by `timeout`, exit 124). Its log: `ScanCraft 0.3.0 (cdf6ecd)`, and
  `egui_wgpu: … backend: Vulkan, device_type: Cpu, name: "llvmpipe (LLVM 19.1.7…)"` — Mesa
  lavapipe.
- `test_installer_wine.sh` (6.8 s): silent install of `ScanCraft-Setup-0.3.0.exe` with
  `/CURRENTUSER`, files in place, `HKCR\.scancraft` → `ScanCraft.Project`, Apps entry
  `DisplayName ScanCraft`, then the uninstaller removes the folder and the file-type key.

Sizes (same sources, same commit):

| Artefact | MSVC | GNU |
| --- | --- | --- |
| `scancraft.exe` | 32 110 080 B (30.6 MiB) | 32 947 781 B (31.4 MiB) |
| portable zip | 22 090 754 B | — |
| `ScanCraft-Setup-0.3.0.exe` | 16 178 442 B | — |

The tools (`mode_check`, `live_scan`, `stream_probe`, `merge_ply`, `solid_ply`) build for MSVC
too and are in the zip.

## Timings

Sandbox: 6 vCPU, 13 GB RAM, Debian trixie.

Cold — empty `$CACHE`, empty target dir, **`RUSTC_WRAPPER=` (no sccache)**, first run on a
machine with only the apt prerequisites:

| Step | Time |
| --- | --- |
| `apt-get install` clang, lld, llvm, osslsigncode, xvfb, mingw-w64 | ~60 s |
| `setup_wine.sh` (download 228 MB, unpack, first prefix) | 10 s |
| `cargo-xwin` download + unpack | 3 s |
| `xwin cache xwin` (CRT + SDK, 631 MB) | 6 min 07 s |
| `build_windows.sh` build step (app + 4 examples, from scratch) | **212 s** |
| zip | 2 s |
| installer (ISCC under Wine; setup install 2 s, compile 8 s) | 10 s |
| checks | <1 s |
| whole cold `build_windows.sh` | 3 min 35 s |

Warm: with the caches in place and no source change the build step is a no-op (a few seconds);
after a new commit (build.rs reruns) it is a relink: 55 s for the app plus the tools. Zip 2 s,
installer 10 s, checks. A full `dev_release.sh` (Windows + Linux) warm: **2 min 13 s**
(Windows 70 s, Linux tarball 59 s, release 4 s).

After the review fixes, a warm `DRY_RUN=1` run took **2 min 11 s** (Windows 68 s, Linux tarball
62 s); the release run that followed rebuilt only the zip and installer (Windows 14 s, Linux
2 s, release 4 s) because the sources had not changed since that run.

`sccache` made almost no difference here (218 s with, 212 s without): the crate set is small
enough that 6 cores compile it in about three minutes; the thin-LTO link is the tail.

## The dev release

`dev_release.sh` (warm) creates the draft release **`build-<short sha>`** from the branch tip
(a draft's URL is `.../releases/tag/untagged-…` until it is published; `gh release list` shows
the name and `gh release view build-<sha>` the assets). The run measured here, after the review
fixes, is **`build-fffda02`** at commit `fffda029` (the branch tip when it ran):

https://github.com/Pixelplanet/scancraft/releases/tag/untagged-d18e30fc1bbc42322eda

| File | Size | SHA-256 |
| --- | --- | --- |
| `scancraft-0.3.0-windows-x64.zip` | 22 091 037 B | `16339b3a…0ef730b3` |
| `ScanCraft-Setup-0.3.0.exe` | 16 180 364 B | `3c91acc0…94cd38b4` |
| `scancraft-0.3.0-linux-x64.tar.gz` | 15 215 185 B | `48a3983f…30440329` |
| `SHA256SUMS` | 289 B | (covers the three) |

`sha256sum -c SHA256SUMS` passes locally on the uploaded files; `pe-checks.txt` of that build
names commit `fffda029…`, and `build-info.txt` records SDK/CRT `10.0.26100` / `14.44.17.14`.
The earlier draft of this branch (`build-cdf6ecd`) was deleted as a draft before this one was
created; the commits after `fffda02` are documentation only (this section).

`dev_release.sh` refuses `v*` tags (tested: `TAG=v1.2.3` exits 2 before building). A second run
for the same commit now stops in the preflight **before building**: a draft has no git tag (so
`git ls-remote` alone would not see it), therefore the script asks GitHub for a release of that
name as well; tested with `TAG=build-cdf6ecd`, which exited 1 before touching `$OUT`.
`build_windows.sh` without `SCANCRAFT_ACCEPT_MSVC_LICENSE=1` prints why it is not using MSVC and
the licence link (it does not print the licence text) and selects `x86_64-pc-windows-gnu`
(tested).

## Review fixes

Verdicts for the review of `a366e1c..agent/j-20261203-083140-1089` (run 2, commits `0868f78`,
`99abcd9`, `564e963`, `f37f40c`, `fffda02`). No finding was refuted.

1. **Stale installer in a dev release — fixed.** `dev_release.sh` deletes the zip, setup,
   tarball, `SHA256SUMS` and `pe-checks.txt` before building, refuses `SKIP_BUILD` /
   `SKIP_INSTALLER`, and `build_windows.sh` deletes the version's setup before `fetch_iscc`
   (inside `installer()` it was already deleted, but only once that ran). Tested: a seeded
   `ScanCraft-Setup-0.3.0.exe` plus a deliberately failing `fetch_iscc`
   (`WINEPREFIX=/nonexistent/prefix`) left no setup behind, and the zip-only build still ended
   with exit 0 and `installer NOT built` in `timings.txt`.
2. **`if step ... installer` hid a failed ISCC run — fixed, with a second bug found on the way.**
   `step()` now runs the command directly and must not be called from a condition; the
   installer gets its own timing and is run in `if installer`, whose last action is the explicit
   "did ISCC produce the setup" check. The first attempt (`step` capturing `"$@" || st=$?`) was
   wrong: bash disables errexit for everything called from an `&&`/`||` list, so `set -e`
   stopped applying to the command a step ran (a failed `cp` in `stage_zip` or a failed cargo
   build would have continued); `fffda02` reverts that and keeps `step` condition-free.
   Tested: a failed ISCC prints `installer NOT built`; a failed zip step now ends with exit 1.
3. **PE checks did not gate anything — fixed.** `pe_checks` returns non-zero for every missing
   or wrong item (x86-64 PE, PE32+, GUI subsystem, dynamic MSVC/UCRT imports, version resource,
   `.rsrc`, every icon frame, embedded commit) and `build_windows.sh` exits 1 after writing both
   reports; `dev_release.sh` also refuses a `pe-checks.txt` containing `WARNING`. The icon
   check now exits non-zero itself and reports a missing/failing `llvm-readobj`. Tested with the
   GNU exe of an older commit (`WARNING: git commit … not found`, return 1), with a missing exe
   (build exit 1), and with the fixed build (no warning, exit 0).
4. **SDK/CRT was not pinned — fixed.** `xwin` is asked for SDK `10.0.26100` and CRT
   `14.44.17.14` (VS 17 channel; `XWIN_SDK_VERSION`/`XWIN_CRT_VERSION`/`XWIN_VERSION`
   override). `cargo-xwin` returns early when its `DONE` file lists the requested
   architectures without looking at versions, so after the build the script parses `DONE` and
   refuses a cache holding other versions (delete `$CACHE/xwin` to fetch the pinned ones).
   `build-info.txt` now records `xwin-version`, `xwin-sdk` and `xwin-crt`; the check passes on
   this cache and a `cargo xwin` build with the same flags works.
5. **Duplicate draft tag / unchecked commit — fixed, report sentence corrected.** `dev_release.sh`
   has a preflight before the build: a release of that name must not exist — `gh release view`
   is asked because a draft has no git tag and `git ls-remote` cannot see it — the tag must not
   exist on `origin`, and GitHub must have the commit; a non-404 error is reported as such
   instead of "the commit is not on GitHub". Tested: `TAG=build-cdf6ecd` (an existing draft)
   exited 1 before the build; a new name passes. The report no longer says a second run fails
   "because its tag exists".
6. **A partial cargo-xwin download was reused — fixed.** The download goes to `.tmp`, is
   SHA-256 checked and only then moved into place; an existing archive that fails the check is
   deleted and downloaded again. Tested: a garbage cached archive was detected and replaced.
7. **Smaller items — fixed.** (a) `objdump`/`strings` output goes to files, so `grep -q`
   cannot cause SIGPIPE under `pipefail` and a present item reads as present; (b) both scripts
   start `Xvfb -displayfd` and use the display number it reports instead of fixed `:97`/`:98`;
   (c) `setup_wine.sh` uses the same default prefix as the other scripts (`$CACHE/winehq/prefix`)
   also after `WINE_VIA_APT=1`, and replacing an unpacked Wine no longer deletes the prefix
   (`find … ! -path "$PREFIX"`); (d) the WineHQ key must contain exactly one primary key with
   the pinned fingerprint — tested with the real key (one, matches) and with a file holding two
   generated keys (two, refused); (e) the report says `coff-x86-64` where llvm-objdump says so
   and "prints the licence link", not the licence text.

The fixes were re-run end to end: a warm `DRY_RUN=1 dev_release.sh` (2 min 11 s) built the
zip, installer and tarball with no `WARNING` in `pe-checks.txt`, `sha256sum -c` passed, the
installer smoke test passed with the dynamic `Xvfb`, and the real run then created draft
`build-fffda02` from the same tip.

## Not verified

- The draft release was created against the real repository; publishing it, and how it looks on
  the releases page once published, was not exercised (`gh release create` with `--draft` only).
- No scanner, no real app workflow under Wine (only `--mock` for 60 s); DirectML/ONNX Runtime and
  the AI features were not exercised.
- The installer's GUI wizard was not clicked through under Wine (silent install only).
- The native Windows build (`build_release.ps1`, `.github/workflows/windows.yml`) was not run
  here; nothing in this change touches it (the MSVC flags match what the PowerShell script sets).

## Follow-ups

- The draft release points at commit `fffda02`; the commits after it are documentation only
  (this section and the review-fix verdicts).
- `scancraft.exe` under Wine prints nothing to stdout; the app log in the prefix
  (`AppData/Local/ScanCraft/logs/`) is the useful source.
