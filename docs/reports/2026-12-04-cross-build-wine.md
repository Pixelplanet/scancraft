# Cross build on the agent pool: the Wine step filled the machine (cause, fix, timings)

Branch `agent/j-20261203-222648-7fb9`, 2026-12-03/04. Scope: `packaging/cross/` and this report; no
application code. Sandbox: 6 CPU, 14 GB, no swap, Debian 13 (DHI), kernel 7.0.14, `ulimit -n`
1048576, `WAYLAND_DISPLAY=wayland-0` set (a socket without a compositor behind it), no `DISPLAY`.

## Result in short

- **Cause (confirmed by removing and installing the package): `libfontconfig.so.1` is not in the
  pool image.** The unpacked WineHQ Wine 11.0 then crashes while it initialises its graphics layer;
  no window station or desktop is ever created; every Wine process that needs the desktop starts
  `explorer.exe /desktop`, which crashes the same way, so `wineboot` starts hundreds of them
  (478 in the first minute, about 10 GB) and never returns. `wineserver -w` has nothing to wait
  for that ever ends.
- **Fix:** install `libfontconfig1`; the scripts now check for it before downloading anything, and
  every Wine start (`wineboot`, `wineserver -w`, the Inno Setup install, `ISCC.exe`, `winepath`,
  the installer smoke test) is bounded by a time limit and a watchdog that stops Wine when
  `explorer.exe` processes pile up or memory runs low (`packaging/cross/wine_guard.sh`).
- **Measured after the fix, from a fresh Wine cache, twice plus a fully cold third run:** the
  prefix takes 11 s, the whole `setup_wine.sh` 18-20 s, the chain finishes with the zip, the
  installer, the tarball, `SHA256SUMS` and a `pe-checks.txt` without a warning; peak memory of the
  whole chain 2.7 GB.
- **Speed:** the Linux tarball (98-117 s) now builds beside the Windows build, during the SDK
  download (network-bound, CPUs 58 % idle). Cold chain 10 min 54 s (run 3).

## 1. Watching first

A sampler (every 5 s: time, `free -m`, the 8 largest processes by RSS, `ps -eo rss,vsz,nlwp,etime,args
--sort=-rss`) and a watchdog (kills Wine at 10 GB used, later also at more than 20 `explorer.exe`, or a
5-minute Wine step; it identifies Wine by `/proc/<pid>/exe`, never with `pkill -f`) ran for the whole
session. Environment: `dist/diag-env.txt` (`ulimit -a`, `nproc`, `free -m`, mounts, cgroup files:
this sandbox is a VM, not a container with a memory cgroup, so "the limit" is the 14 GB of the VM).

## 2. Reproduction

`rm -rf ~/.cache/scancraft-windows/winehq; packaging/cross/setup_wine.sh` (the unmodified script) at
22:17:51:

```
time     used MB   available MB
22:17:46     495       13563
22:17:51    2756       11302      <- "creating the Wine prefix" started
22:17:56    4925        9132
22:18:02    7056        7002
22:18:07    8511        5547
22:18:12   10384        3674      <- watchdog: used > 10000 MB, Wine killed
```

The sampler's top-RSS list shows no single big process: dozens of
`C:\windows\system32\explorer.exe /desktop` at 10-15 MB RSS each (`ps` shows 478 of them after the
kill, all children of init; `pgrep -c explorer.exe`). So nothing "leaks"; it is a process storm.
The watchdog's first stop did not end it (the processes were already detached from the script), the
second kill by executable path did. The watchdog logged 22 storms over the investigation, each
stopped within seconds once the explorer-count rule existed.

## 3. Finding the cause

Hypotheses from the brief, tested against a fresh prefix each time (explorer count and used memory
every 2 s, 100 s limit):

| Hypothesis | Result |
| --- | --- |
| open-file limit (`ulimit -n` 1048576 vs 1024) | storm in both cases: **not the cause** |
| no display / `WAYLAND_DISPLAY` set without a compositor | storm with no display, with `WAYLAND_DISPLAY` unset, and with a running `Xvfb` + `DISPLAY` and `WAYLAND_DISPLAY` unset: **not the cause** |
| `WINEESYNC/FSYNC/NTSYNC=0`, `LC_ALL`, clean environment (`env -i`) | storm in all: not the cause |
| WoW64 32-bit prefix setup | the storm happens before any 32-bit program starts |
| change of the image | yes: `libfontconfig.so.1` is absent (below) |

What the traces show (`dist/diag-evidence.txt`):

1. `WINEDEBUG=err+all`: `err:msg:get_server_queue_handle Cannot get server thread queue` and
   `err:win:get_desktop_window failed to create desktop window`, over and over, in `wineboot.exe`,
   `rundll32.exe` and each new `explorer.exe`.
2. `+server`: `get_process_winstation() = 0 {handle=0}` and `get_msg_queue_handle() =
   INVALID_HANDLE`; not one `create_winstation` / `create_desktop` request in the whole run. The
   server's `create_thread_input` (`server/queue.c`, Wine 11.0) needs the thread's desktop, so
   no queue can exist.
3. `+relay`: `win32u.NtUserInitializeClientPfnArrays()` returns `retval=c0000005`. In Wine 11.0
   (`dlls/win32u/class.c`) that call runs `init_user()`, whose last steps are `winstation_init()`
   (creates `WinSta0` and the desktop) and the desktop class: they never run.
4. `+seh`: `handle_syscall_fault code=c0000005 addr=(nil) ip=0` in the `win32u.so` Unix side, i.e. a
   call through a NULL function pointer. The last trace line before it is the registry writes of
   the font registration (`Marlett`, `Tahoma`, `Wingdings` ...).
5. Libraries: `strings win32u.so` shows `libfreetype.so.6` and `libfontconfig.so.1` as dlopen
   targets; `/usr/lib/x86_64-linux-gnu` had `libfreetype.so.6` and **no `libfontconfig`**. (`libX11`,
   `libXext`, `libXrandr`, `libXrender`, `libgnutls`, `libwayland-client` were there; the
   `winewayland.so` driver lacks `libwayland-egl` / `libxkbcommon`, which does not matter here.)
6. **A/B:** `sudo apt-get install -y libfontconfig1` (1 package) - fresh prefix in 11 s, 846 files in
   `drive_c/windows/syswow64`, no explorer storm, with the sandbox's own environment (no `DISPLAY`,
   `WAYLAND_DISPLAY` set). `sudo dpkg -r --force-depends libfontconfig1` - the storm is back
   (251 explorers in 2 s), and the new guard stops it (below). Installed again afterwards.

Likely why the 2026-12-03 measurement (10 s) worked: the earlier sandbox image had fontconfig.
That is an inference; the old image is gone. WineHQ's own `winehq-stable` package depends on
`libfontconfig1`; the unpack-without-apt route of `setup_wine.sh` skips such dependencies, which
is how the requirement got lost.

## 4. The fix (`packaging/cross/`)

- `wine_guard.sh` (sourced by the three scripts that start Wine):
  - `wine_check_host_libs`: refuses early (before the 228 MB download) when `libfontconfig.so.1` or
    `libfreetype.so.6` is missing, with the apt command. (Looks in the library directories; the
    pool image's `ld.so.cache` does not list them although `dlopen` finds them.)
  - `wine_guarded SECONDS CMD...`: `timeout --kill-after=10`, plus a once-a-second watchdog:
    more than `WINE_MAX_EXPLORERS` (6) `explorer.exe` processes, or less than `WINE_MIN_AVAIL_MB`
    (1500) available memory, stops all Wine processes of the user (`wineserver -k`, then SIGKILL by
    executable path) and returns 125; a timeout returns 124.
  - Tested: broken Wine (fontconfig removed): `Wine stopped: 251 explorer.exe processes ...`
    after 2 s, rc 125, memory unchanged (used 572 MB); `wine_guarded 3 sleep 30` rc 124 with the
    message; low-memory rule simulated with `WINE_MIN_AVAIL_MB=999999` rc 125; `true` rc 0 and a
    failing command's own exit code passes through.
- `setup_wine.sh`: preflight, `wineboot -i` under `wine_guarded` (240 s), wait for `syswow64/
  kernel32.dll` at most 60 s (was 180), `wineserver -w` under `wine_guarded` (90 s; was unbounded
  and was where the first sandbox hung), prints the prefix time. The prefix is also re-made when
  `system.reg` is missing.
- `build_windows.sh`: preflight and "no ready prefix" check before installing Inno Setup; the
  Inno Setup install (300 s), `ISCC.exe` (600 s) and `winepath` (60 s) run bounded.
- `test_installer_wine.sh`: the same preflight; every `timeout N wine ...` is `wine_guarded N wine ...`.
- No `ulimit -n` cap: measured not to matter, so not added.
- `README.md`: prerequisites (libfontconfig1), "If Wine misbehaves", the pool command with
  `libfontconfig1`, measured times. `.gitignore`: `/dist/` (the job output folder; the
  sampler logs there are artifacts, not commits).

## 5. Proof: the chain, three times

`setup_wine.sh` from an empty `winehq` cache, then
`SCANCRAFT_ACCEPT_MSVC_LICENSE=1 DRY_RUN=1 OUT=$PWD/dist packaging/cross/dev_release.sh`
(logs `dist/diag-run{1,2,3}.txt`, samples `dist/diag-sampler.txt`, steps `dist/diag-steps.txt`):

| Step | Run 1 (cold SDK, serial tarball) | Run 2 (Wine cache fresh, SDK and target warm) | Run 3 (everything cold, tarball beside the build) |
| --- | --- | --- | --- |
| `setup_wine.sh` (download, unpack, prefix) | 20 s (prefix 11 s), peak used 949 MB | 18 s, 892 MB | 18 s, 879 MB |
| SDK/CRT download (`xwin`, 631 MB) | 8 min 24 s, 813 MB | 0 | 8 min 35 s, 972 MB (alone), 2.3 GB while the tarball built beside it |
| Windows cargo build | 3 min 15 s after the download, peak 2.7 GB | 71 s (app relink only), 2.1 GB | 1 min 57 s, 2.2 GB |
| Inno Setup install + `ISCC.exe` | 19 s, 961 MB | 17 s, 1.0 GB | 17 s, 1.0 GB |
| Linux tarball | 98 s, 2.2 GB | 2 s | 117 s, hidden in the download |
| whole `dev_release.sh` | 13 min 44 s | 1 min 35 s | **10 min 54 s** |

(Run 1 compiled with a cold sccache, runs 2 and 3 with a warm one; the tarball's saving is the
117 s it no longer adds.) Each run produced the zip (22.5 MB), `ScanCraft-Setup-0.3.0.exe`
(16.8 MB), the tarball (15.3 MB), `SHA256SUMS` and `pe-checks.txt`; `grep -c WARNING pe-checks.txt`
= 0 in all three: x86-64 PE32+, GUI subsystem, no `VCRUNTIME*`/`MSVCP*`/`api-ms-win-crt-*`
imports (static CRT), `.rsrc`, ProductName, 7 icon frames, the commit embedded, xwin SDK
10.0.26100 / CRT 14.44.17.14, Inno 6.7.4 under wine-11.0. The zip, installer and tarball are not byte-identical between runs, also not between runs 1 and 2
(same commit `4097e9d`): different SHA-256 each time (zip `49311690...` / `fa868c7f...`, installer
`b2806247...` / `61c45c96...`). The builds are not reproducible (timestamps in the archives and
installer; not investigated). Run 3 was built from the next commit.

`test_installer_wine.sh dist/ScanCraft-Setup-0.3.0.exe` (after run 2, 6 s): `SETUP_EXIT=0`, install
folder in place, `ScanCraft.Project` file-type key and the Apps entry present, `UNINSTALL_EXIT=0`,
folder and key gone.

Peak memory over all three runs: **2.7 GB used** (cargo and the linker); no step of Wine above
1.1 GB. The watchdog (10 GB) never fired after the fix.

## 6. Speed: what was measured, what was changed

- Memory is not a constraint (2.7 GB of 14 GB), so no cargo job-count change.
- The cold chain is dominated by the SDK download (8.5 min, 631 MB, ~1.3 MB/s today vs 6 min on
  2026-12-03; `cargo-xwin` is already called with `--xwin-arch x86_64`, the smallest set). It uses 42 %
  of the CPUs (16 % user, 26 % system), the rest idle. Nothing cheap shortens it here; keeping
  `$CACHE/xwin` between jobs would (pool-side, not in the repository).
- **Changed:** `dev_release.sh` starts the Linux tarball build beside the Windows build (its output
  in `$OUT/linux-build.log`, printed afterwards; killed if the Windows build fails; a warm run is
  serialised by cargo's own target-directory lock, so it takes as long as before). Saved 117 s of
  the cold 13 min; measured in run 3. Outputs unchanged (same files, PE checks, static CRT).
- A warm run after any `git` operation that rewrites `.git/index` (commit, checkout, the app build
  script's own `git status`) relinks the app crate: 65-71 s. Confirmed with `touch .git/index`
  (68 s) against 3 s without. Not changed: that is the app's `build.rs` (out of scope), and the
  pool flow builds once per checkout.
- The compile of the app crate itself (lld, 1 min 49 s of the cold 3 min) is the profile's choice
  (outside `packaging/cross/`).

## 7. What is still unknown

- Which function pointer in `win32u.so` is NULL without fontconfig (the bug is in Wine 11.0's
  handling of a missing fontconfig, not in this repository). Not traced with gdb to the symbol;
  the A/B on the package is conclusive for the trigger, not for the exact line. Worth a report to
  WineHQ if it reproduces with the distribution's `winehq-stable` (which would install the
  library, so only for unpack-style installs).
- Whether a Wine started with a *different* missing library (`libX11` when a display is wanted,
  `libgnutls`) behaves badly; the guard would stop a storm, but the preflight checks only the two
  libraries that were proven needed.
- The previous sandbox image is gone, so "the old image had fontconfig" is inferred.
- Why the artefacts differ byte for byte between builds of the same commit (see section 5).
- `ap start ... --artifacts` in the README does not list `dist/diag-*.txt`; add it for a diagnostic
  run.
