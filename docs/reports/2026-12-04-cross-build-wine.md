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
  every native Wine start (`wineboot`, `wineserver -w`, the Inno Setup install, `ISCC.exe`,
  `winepath`, the installer smoke test) is bounded by a time limit and a watchdog that stops the
  Wine processes of its own prefix when `explorer.exe` processes pile up or Wine itself uses too
  much memory (`packaging/cross/wine_guard.sh`; reworked after two independent reviews, sections 8
  and 9; local follow-up fixes in sections 10 and 11). With `WINE_MODE=docker` the `ISCC.exe` run
  has the time limit only, no watchdog (section 10).
- **Measured after the fix:** the prefix takes 11 s, the whole `setup_wine.sh` 16-20 s. Four chains
  ran from a fresh Wine cache (three before the review fixes, plus the **final run on a clean tree
  at `a1631bd`** with SDK, target dir, Inno download and sccache all cold: 10 min 58 s). Each ended
  with the zip, the installer, the tarball, `SHA256SUMS` and a `pe-checks.txt` without a warning.
  Peak memory: 4.3 GB used (cold compile), at least 9.8 GB available.
- **Speed:** the Linux tarball (98-210 s, depending on sccache) now builds beside the Windows
  build, inside the 7-8.5 min SDK step. That step is **not network-bound** as first written: the
  network is idle for most of it and `cargo-xwin` uses about two of six cores (section 6).
- **Not tested:** that two runs of the same commit give the same timings (the runs had different
  inputs, see section 5) and that the artifacts are reproducible byte for byte.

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

(The rows of this table were run interactively; their outputs were not kept as files. What was
kept is the trace evidence below and the A/B, in `dist/diag-evidence.txt`.)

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
    `libfreetype.so.6` is missing, with the apt command. (Looks in the library directories;
    `ldconfig -p` listed only 26 entries on the pool image although `dlopen` finds the libraries.)
    It runs in `setup_wine.sh` (first thing), in `build_windows.sh` (right after the prerequisites,
    unless `SKIP_INSTALLER=1` or Docker mode, so a missing library does not cost the SDK download
    and the compile before it shows) and in `test_installer_wine.sh`.
  - `wine_guarded SECONDS CMD...`: `timeout --kill-after=10`, plus a once-a-second watchdog over
    the Wine processes **of the command's `WINEPREFIX`** (executable name `wine*`, `WINEPREFIX` in
    `/proc/<pid>/environ`; nothing else is ever signalled): more than `WINE_MAX_EXPLORERS` (6)
    `explorer.exe`, or the anonymous resident memory of those processes (the sum of `RssAnon`
    from `/proc/<pid>/status`; shared Wine DLLs are not counted once per process) above
    `WINE_MAX_RSS_MB` (6000), or less than `WINE_MIN_AVAIL_MB` (1500) available **and** that sum
    above `WINE_LOW_MEM_RSS_MB` (1500); a process without an `RssAnon` line (older kernel) counts
    with its resident pages from `/proc/<pid>/statm`. (Before `c63339b`: resident pages from
    `statm` for every process.)
    Then `wineserver -k` and SIGKILL of those processes; exit 125. A timeout is 124; any other exit
    status passes through.
  - Messages go to the stderr the caller had when sourcing the file, also when the call itself
    redirects stderr.
  - Test results: section 8 and `dist/diag-guard-tests.txt`.
- `setup_wine.sh`: preflight, `wineboot -i` and the wait for `syswow64/kernel32.dll` (at most 60 s,
  was 180) as one `wine_guarded` command (240 s), `wineserver -w` under `wine_guarded` (90 s; was unbounded
  and was where the first sandbox hung), prints the prefix time. The prefix is also re-made when
  `system.reg` is missing.
- `build_windows.sh`: early preflight (see above) and "no ready prefix" check before installing Inno Setup; the
  Inno Setup install (300 s), `ISCC.exe` (600 s) and `winepath` (60 s) run bounded.
- `test_installer_wine.sh`: the same preflight; every `timeout N wine ...` is `wine_guarded N wine ...`.
- No `ulimit -n` cap: measured not to matter, so not added.
- `dev_release.sh`: the Linux tarball builds beside the Windows build (section 6).
- `README.md`: prerequisites (libfontconfig1), "If Wine misbehaves", the pool command with
  `libfontconfig1`, measured times. `.gitignore`: `/dist/` (the job output folder; the
  sampler logs there are artifacts, not commits).

## 5. Proof: the chain, four runs

`setup_wine.sh` from an empty `winehq` cache, then
`SCANCRAFT_ACCEPT_MSVC_LICENSE=1 DRY_RUN=1 OUT=$PWD/dist packaging/cross/dev_release.sh`
(logs `dist/diag-run{1,2,3}.txt`, samples `dist/diag-sampler.txt`, steps `dist/diag-steps.txt`).
What was cold in each run, and which tree it built:

| Run | Tree | Wine cache | SDK, target dir | sccache |
| --- | --- | --- | --- | --- |
| 1 | started at `f830790`; `4097e9d` was committed while it ran, so the scripts changed under it | fresh | cold | cold |
| 2 | `4097e9d` | fresh | warm | warm |
| 3 | `20da21b` plus uncommitted edits (dirty tree) | fresh | cold | warm |
| final | `a1631bd`, clean tree | fresh | cold | **cold** (`SCCACHE_RECACHE=1`: 960 requests, 833 misses) |

| Step | Run 1 | Run 2 | Run 3 | Final |
| --- | --- | --- | --- | --- |
| `setup_wine.sh` (download, unpack, prefix) | 20 s (prefix 11 s), peak used 949 MB | 18 s, 892 MB | 18 s, 879 MB | 16 s, 569 MB |
| SDK/CRT step (`xwin`, 631 MB) | 8 min 24 s, 813 MB | 0 | 8 min 35 s, 972 MB (alone), 2.3 GB while the tarball built beside it | 7 min; 822 MB alone, 2.9 GB with the tarball's cargo beside it |
| Windows cargo build after the SDK step | 3 min 15 s, peak 2.7 GB | 71 s (app relink only), 2.1 GB | 1 min 57 s, 2.2 GB | about 3 min 40 s in all, peak **4.3 GB** (cold sccache) |
| Inno Setup install + `ISCC.exe` | 19 s, 961 MB | 17 s, 1.0 GB | 17 s, 1.0 GB | 10 s, 809 MB |
| Linux tarball | 98 s, 2.2 GB | 2 s | 117 s, hidden in the SDK step | 210 s, hidden in the SDK step |
| whole `dev_release.sh` | 13 min 44 s (tarball after the build) | 1 min 35 s | 10 min 54 s | **10 min 58 s** |

Run 3 and the final run both have the tarball beside the build and have alike totals; they differ
in sccache, tree and the day's network and CPU, which are not separated here. Four runs with different
inputs are not a repeat: **reproducibility of the timings is not tested** (no two runs share the
same tree and the same cache state), and the spread between runs is unknown.

Each run produced the zip (22.5 MB), `ScanCraft-Setup-0.3.0.exe` (16.8 MB), the tarball (15.3 MB),
`SHA256SUMS` and `pe-checks.txt`; `grep -c WARNING pe-checks.txt` = 0 in all four: x86-64 PE32+, GUI
subsystem, no `VCRUNTIME*`/`MSVCP*`/`api-ms-win-crt-*` imports (static CRT), `.rsrc`, ProductName,
7 icon frames, the full commit embedded (the final run: `a1631bde...`, from `build-info.txt`,
`release-notes.md` and the exe), xwin SDK 10.0.26100 / CRT 14.44.17.14, Inno 6.7.4 under wine-11.0.
**Byte-for-byte reproducibility is not tested:** the zip and installer of runs 1 and 2 have
different SHA-256 (zip `49311690...` / `fa868c7f...`, installer `b2806247...` / `61c45c96...`), but
the two runs did not build exactly the same inputs (table above), so this shows nothing either way.

`test_installer_wine.sh dist/ScanCraft-Setup-0.3.0.exe`, after run 2 (6 s) and after the final run
(5 s, `dist/diag-guard-tests.txt`): `SETUP_EXIT=0`, install folder in place, `ScanCraft.Project`
file-type key and the Apps entry present, `UNINSTALL_EXIT=0`, folder and key gone.

Peak memory (`dist/diag-final-peaks.txt` for the final run): **4.3 GB used** in the cold Windows
compile, 2.7 GB in runs 1-3; no Wine step above 1.1 GB. The 10 GB watchdog of the investigation
never fired after the fix, and the library guard never fired in the real chain runs.

## 6. Speed: what was measured, what was changed

- Memory is not a constraint (4.3 GB of 14 GB at the worst), so no cargo job-count change.
- The cold chain is dominated by the SDK step (7-8.5 min; `cargo-xwin` is already called with
  `--xwin-arch x86_64`, the smallest set). I first wrote "network-bound"; the measurement of the
  final run (`dist/diag-net.txt`, receive bytes and top CPU every 5 s) says otherwise: the network
  moved 153 MB in **one** 5 s burst at 07:05:14 and ~0 bytes/s for the rest of the step, while
  `cargo-xwin` used 170-218 % CPU (about two of six cores) from 07:03:50 to 07:07:20. So the step is
  mostly unpack/splat work on a few cores, and the burst is the download. (Earlier runs measured
  42 % CPU use overall, 16 % user / 26 % system; the ~1.3 MB/s average of run 1 is the 631 MB over
  the whole step, not a transfer rate.) Nothing cheap shortens it here; keeping `$CACHE/xwin`
  between jobs would (pool-side, not in the repository).
- **Changed:** `dev_release.sh` starts the Linux tarball build beside the Windows build (its output
  in `$OUT/linux-build.log`, printed afterwards; killed as a process group if the Windows build
  fails, tested in T6 of `dist/diag-guard-tests.txt`; a warm run is serialised by cargo's own
  target-directory lock, so it takes as long as before). Saved the tarball's 98-210 s of the cold
  chain; measured in run 3 and the final run. Outputs unchanged (same files, PE checks, static CRT).
- A warm run after any `git` operation that rewrites `.git/index` (commit, checkout, the app build
  script's own `git status`) relinks the app crate: 65-71 s. Confirmed with `touch .git/index`
  (68 s) against 3 s without (run 1 session; the timings are in `dist/diag-guard-tests.txt`, the
  command output was not kept). Not changed: that is the app's `build.rs` (out of scope), and the
  pool flow builds once per checkout.
- The compile of the app crate itself (lld, 1 min 49 s of the cold 3 min in run 1) is the profile's
  choice (outside `packaging/cross/`).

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
- The pool's `--artifacts` list in the README names the build outputs and `dist/pe-checks.txt`,
  `timings.txt`, `dev-timings.txt`, `linux-build.log`; add `dist/diag-*.txt` for a diagnostic run.
- Claims without a kept log: the hypothesis rows of section 3 (run interactively), the
  `touch .git/index` comparison (68 s / 3 s) and the old image having fontconfig (inferred).

## 8. Review findings and what was done

An independent review of the first three commits found 15 points. Fixed in `a1631bd` and this
commit (tests: `dist/diag-guard-tests.txt`, T1-T6, run at `a1631bd`):

- The watchdog killed every process whose executable lay under `/usr/*` or the Wine directory,
  across prefixes (it could kill an apt-installed system Wine or a second job's Wine). Now only
  `wine*` executables that carry the same `WINEPREFIX` are killed. T4: a timeout in prefix B left
  prefix A's 10 Wine processes alone; T5 (`WINE_DIR=/usr/bin`): canary processes and the shell alive.
- The memory rule counted all memory, so a parallel cargo build could stop a healthy Wine. It now
  needs Wine's own RSS to be large too. T3: another process holding 9 GB, no stop (rc 0); T3b with
  a Wine process present and a low `WINE_LOW_MEM_RSS_MB`: stop (125).
- Timeouts and a failed Windows build in `dev_release.sh` left grandchildren running (the tarball's
  cargo): the Linux build runs in its own process group, killed as a group. T6: no orphans.
- Exit 137 is a timeout only when the time limit has elapsed (T2c: 137 early is reported as it is);
  a memory trigger after the command already exited 0 is a success (by code path; **not simulated**,
  the race window is one second).
- The guard's messages were lost when a caller redirected stderr (T1c: the message reaches the
  terminal), `wineboot` and the kernel32 wait share one limit, no `pgrep` dependency, and the
  library check also runs early in `build_windows.sh`.
- Storm test (T1): with `libfontconfig` hidden, `wineboot -i` was stopped after 3 s (296 explorers,
  rc 125, memory back to 452 MB, no Wine process of the prefix left); `setup_wine.sh` refuses with the
  apt command (T1b, rc 1); past the check it stops the storm in 15 s (T1c). The library was restored
  afterwards. **Caveat found in run 3 (section 9):** T1 ran the guard from a script without
  `set -e`, and T1c only partly worked; run as a non-root user through `setup_wine.sh` (which sets
  `set -euo pipefail`), the `a1631bd` guard did **not** stop the storm (T7). T1/T1c therefore do
  not show that the `a1631bd` guard works in the real scripts; T8-T11 (section 9) test the fix.
- Timing, reproducibility, the artifact list and the "network-bound" claim in this report and the
  README were corrected as written in sections 5-7.

## 9. Second review round (run 3): the scan ended at the first unreadable process

A fresh reviewer found that the `/proc` scan of `wine_guard.sh` stopped at the first process whose
`environ` could not be read, **under `set -euo pipefail`** (errexit is still active inside the
watchdog subshell and inside `< <(wg_wine_procs)`). As a normal user the first entry, `/proc/1`, is
unreadable, so the watchdog saw no processes at all and `wine_kill_all` killed none. My earlier
tests ran the guard from a script without `set -e` (T1: 3 s) or with a partial effect (T1c, 15 s),
and as a user (`agent`) whose environment I did not compare with the scripts'. Reproduced in run 3
as a second non-root user (`wgtest`, own Wine tree copy), library hidden, old `a1631bd` guard
through `setup_wine.sh`: no stop; an independent brake (kill at 8 GB used) fired after 18-19 s with
1682-2552 `explorer.exe` processes. (`dist/diag-guard-tests.txt`, T7.)

Fixed: the scan runs in a subshell with errexit off and the redirect failure inside a `{ ...; }
2>/dev/null` group; both sides of the `WINEPREFIX` comparison lose trailing slashes (children carry
the value as written); the watchdog subshell sets `set +e`; a flag file is written through a
temporary name and `mv`; with an empty `WINEPREFIX` the watchdog is off with a message and nothing
is killed (`wine_kill_all` returns at once); memory is `RssAnon` from `/proc/<pid>/status`, not
resident pages that count shared DLLs once per process. Also: `dev_release.sh` gives the Linux job
`</dev/null` (with `set -m` a terminal's SIGTTIN would stop it; a SIGKILL of the script no longer
reaches the group, TERM/INT/exit do), and `setup_wine.sh` kills the half-made prefix's Wine when
`wineboot` itself fails. `test_installer_wine.sh` at `c63339b`: the final verdict needs setup and
uninstall to exit 0 and the post-uninstall key check to answer 1 (key missing); it prints
"file type key check failed" only when that key check itself returns something other than 0 or 1
(for instance 124/125). A 124/125 of setup or uninstall changes only the final "TEST FAILED" line.
The two post-install checks (file-type key, Apps entry) were printed but not part of the verdict,
so a 124/125 or a missing key there still passed; fixed in section 10.

Tests as `wgtest` (T8-T11): `setup_wine.sh` with the library hidden and a `WINEPREFIX` ending in `/`
stops the storm after 3 s (285 explorers, exit 1, no Wine process left, memory 487 MB); the
preflight refuses with the apt command; a timeout in prefix B leaves prefix A's 9 processes alone
(A named with and without a trailing slash); an empty `WINEPREFIX` kills nothing; a healthy
`setup_wine.sh` makes the prefix in 11 s.

Warm run after the fixes (same section of `dist/diag-guard-tests.txt`): `setup_wine.sh` +
`DRY_RUN=1 dev_release.sh` ended with rc 0 in 3 min 12 s. Prefix and SDK were warm; the tree was
dirty, so cargo rebuilt the app (174 s), with the Linux tarball beside it (86 s). `pe-checks.txt`
has no WARNING; zip, installer and tarball are present. The installer smoke test: setup and
uninstall exit 0, install folder and file-type key removed afterwards (that was the `c63339b`
smoke test, whose verdict did not yet include the two post-install checks; section 10).

Not tested in run 3 (not among T7-T11 and the warm run):

- T6 (the Linux job killed as a process group when the Windows build fails) was not re-run after
  the `</dev/null` change in `dev_release.sh`.
- A cold chain (fresh SDK, target dir and sccache) with the `c63339b` scripts; the warm run above
  is the only full run of them.
- The memory triggers with `RssAnon` against a real Wine that grows (only the explorer-count rule
  was triggered by a real storm).
- `WINE_MODE=docker`.

## 10. Round 4 (local fixes after the third review)

A third review (each finding confirmed by two independent skeptics) found that some failures of a
guarded step were still dropped. Fixed on a Windows PC, without Wine or Linux:

- `build_windows.sh`, `installer()`: it runs inside `if` (errexit off), and the status of ISCC was
  never looked at; only the existence of the setup was. Now every `winepath` result is stored and
  checked first (a guarded `winepath` that is stopped prints nothing; ISCC is not started with an
  empty path), and any non-zero ISCC status (124 time limit, 125 watchdog, or ISCC's own error;
  in Docker mode 125 is `docker run`'s own error and the message says so, section 11)
  deletes `ScanCraft-Setup-<version>.exe` and fails the installer step; the build then goes on with
  the zip only and says "installer NOT built", as before for a failed installer.
- `build_windows.sh`, `fetch_iscc()`: the Inno Setup install's status was discarded (`|| true`) and
  any folder with `ISCC.exe` was accepted. Now a non-zero status or a missing `ISCC.exe` deletes
  the install folder and fails; a finished install writes `.scancraft-install-complete` in it, and
  a folder without that marker is removed and installed again. A prefix from before this change
  therefore reinstalls Inno Setup once (about 10 s, one extra "installing Inno Setup" line).
- `build_windows.sh`, `iscc_run()` with `WINE_MODE=docker`: ran without any limit. Now
  `timeout --kill-after=10 $ISCC_TIMEOUT docker run --init --name ...`, the container removed by
  name when the limit expires (status 124). The watchdog does not apply in Docker mode (the README
  said every `ISCC.exe` start was guarded; it now says this one has the time limit only).
- `test_installer_wine.sh`: the two post-install registry checks (file-type key, Apps entry) are
  stored and must both be 0 for the test to pass; "file type key removed" is only printed when the
  key was seen after the install (otherwise: "absent after uninstall, but it was not seen after the
  install either"). The healthy output is unchanged; the "TEST FAILED" line names all five statuses.
- `setup_wine.sh`: `WINEPREFIX` and `WINE_ROOT` lose trailing slashes (never `/` to empty) before
  the re-unpack, which keeps the prefix by comparing paths as literal strings (was `find ! -path`,
  which deleted a prefix named with a trailing slash and read glob characters as a pattern). An
  entry of `WINE_ROOT` that holds the prefix further down is kept as well. (Section 11: both
  sides are now canonical paths.)
- This report (sections 4, 8, 9, summary) and the README now say what the code does.

Tested only with bash fakes in Git Bash (bash 5.3), one script per code finding: fake `wine_guarded`
/ `winepath` / ISCC for `installer()` and `fetch_iscc()` (functions taken from
`build_windows.sh`), a fake `docker` for `iscc_run()`, and the real `test_installer_wine.sh` and
`setup_wine.sh` with fake `wine`, `wineserver`, `curl`, `sha256sum` and `dpkg-deb`. Each script fails
on `c63339b` and passes after the change; the healthy cases give the same output and files as
before. `bash -n` on every script; shellcheck was not available.

Not tested in rounds 4 and 5: anything with a real Wine, Inno Setup, Docker or Linux `/proc`. The Linux
run (warm and cold chain, the smoke test, a stopped ISCC) comes after; in particular it must show
that the real Inno Setup install under Wine exits with status 0 (until now its status was never
checked, so a Wine that returns non-zero after a good install would now fail the installer step).

## 11. Round 5 (verifier notes on round 4)

Independent verifiers re-checked the round 4 fixes and found four smaller problems, all fixed:

- `setup_wine.sh`: the re-unpack still kept the prefix only when `WINEPREFIX` and `WINE_ROOT` were
  spelled alike. A `CACHE` ending in `/` (so `WINE_ROOT` = `.../cache//winehq`) with an explicit
  `WINEPREFIX`, an internal `//`, `/./`, `..`, a relative path or a symlink deleted the prefix. Both
  sides are now canonical (`realpath -m`, a new required tool) before the comparison; a failing
  `realpath` stops the script without deleting.
- `build_windows.sh`, `installer()`: in `WINE_MODE=docker` a status 125 (Docker's own error: no
  daemon, image pull, name conflict) was explained as "Wine stopped by the watchdog", which Docker
  mode does not have. The message now names the cause by mode.
- The summary of this report said every Wine start had a watchdog; it now says native Wine and
  notes Docker mode's time limit only, as the README does.
- Section 4 and the README did not say that a process without `RssAnon` counts with its resident
  pages from `statm`, and the note about `c63339b` read as if that commit still used `statm`.

Tested with bash fakes in Git Bash: the round 4 `setup_wine.sh` test with eight new spellings (a
`CACHE` with a trailing `/`, internal `//`, `/./`, `bin/../`, a relative `WINEPREFIX`, a relative
`WINE_ROOT`, a prefix outside `WINE_ROOT`, a symlink), 11 checks failing before and all passing
after; a new `installer()` test with a fake `docker` that exits 125 (fails before, passes after;
native mode still names the watchdog). The round 4 tests still pass.
