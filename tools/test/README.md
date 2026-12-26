# tools/test — test-suite timing helpers and the selective test runner

Helpers and raw data for measuring what the test suite costs, so that after a change only
what the change can break has to run (see `docs/reports/2026-12-25-test-suite.md`).

## Files

- `time_tests.sh` — times every single test of one compiled libtest program.
- `test-times-2026-12-25.txt` — raw per-test times of the whole workspace, measured on
  2026-12-24/25 (Linux, 4 CPUs, release build). One line per test:
  `<test name>\t<seconds>` (3 decimals), `<test name>\tignored` (never ran, no duration),
  or `<test name>\tFAILED:<seconds>` (failed, with its own measured seconds).
  Sorted by test name (`LC_ALL=C sort`). Test names are unique across all 65 programs
  (verified), so the name alone identifies a test; the report says which program each
  name belongs to.

## How the times were measured

Stable Rust has no per-test timing (`--report-time` needs nightly), and `cargo nextest`
was not used because it runs every test in its own process, which changes how this
suite behaves (shared temp files, the scanner lock, in-process state). Instead:

1. Build everything once: `cargo test --release --no-run --workspace -j 4`
   (on an 8 GB machine a full build can OOM at `-j 4`; `-j 2` worked, see the report).
2. Enumerate the compiled test programs:
   `cargo test --release --no-run --workspace --message-format json | jq -r '
     select(.reason=="compiler-artifact" and .executable != null
            and .target.test == true and .profile.test == true)
     | [.target.name, .executable] | @tsv'`
   (`.profile.test == true` excludes the plain app binary, which is not a test harness.)
3. For each program, run it the way `cargo test` runs it (working directory = the
   package root, stdin from /dev/null):
   `tools/test/time_tests.sh TIMES_FILE PROGRAM --skip discovery`
   The script runs the program with `--test-threads=1` and stamps every finished
   `test <name> ... ok` line; the difference between two stamps is that test's
   wall-clock seconds. It writes each line to TIMES_FILE **incrementally, while the
   program runs** (a killed run keeps the times collected so far), takes stdin from
   /dev/null itself, and stamps a FAILED test's own seconds as `FAILED:<s>` so a failure
   is never added to the next test's time. Stamping uses a bash `while read` loop with
   `$EPOCHREALTIME` (fallback: one `date +%s.%N` per line). An awk-based stamper was
   tried first and rejected: awk buffers pipe input while it also runs `date` via
   `cmd | getline`, which destroys the timing. The first test's time includes process
   start-up (a few ms to ~100 ms). libtest accepts `--exact` only once; pass several
   test names as positional filters: `PROGRAM --exact name1 name2`.
4. Programs ran one at a time per lane, up to 3 lanes side by side on 4 CPUs, except
   `scancraft-driver-revopoint`, whose programs always ran alone and sequentially
   (they share the temp-file lock `scancraft-scanner.lock` with each other and with
   some app tests), and the app bin, which ran after them. Two tests affected by a
   stamping bug (fixed in `time_tests.sh`) were re-measured solo; see the report.

Always pass `--skip discovery` (those tests send network packets) and read the real
exit code plus the `test result:` line — a pipe hides the exit code; the script
reports it via `PIPESTATUS` and prints the `test result:` line through.

## Reproducing the report's dependency tables

Crate edges (normal/dev/build) from cargo metadata:

```
cargo metadata --format-version 1 --no-deps | jq -r '
  .packages[] as $p | $p.dependencies[]
  | select(.kind == null or .kind == "dev" or .kind == "build")
  | [$p.name, .name, (.kind // "normal")] | @tsv' | sort -u
```

The transitive reverse closure ("change X -> tests of which crates can break") is a
plain graph reachability over those edges; dev-dependencies are included on purpose.
App module edges: parse `mod`/`#[path]`/`include!` declarations in
`apps/scancraft/src/*.rs` for the module tree, then grep `use crate::...` and
`crate::<module>::` references per file for the edges; count direct reverse fan-in per
module. The measured per-crate and per-module totals in the report come from grouping
`test-times-2026-12-25.txt` by program (crate) and by the first `::` segment of the
test name (app module).

## Portability

`time_tests.sh` runs in Git Bash on Windows and in Linux: bash + awk + date only,
no GNU-only tools beyond what Git Bash ships. Keep it LF (`.gitattributes` enforces
that for `*.sh`); it strips `\r` from the program output, so CRLF-printing Windows
binaries are handled. Quote paths — they can contain spaces. (Written for both;
only Linux was available to test on, see the report's assumptions.)

## run.sh — run only what a change can break

`tools/test/run.sh` is the front end; `plan.py` does the choosing (pure Python, stdlib
only — the same Python `tools/eval` needs). The map `test-map-2026-12-25.txt` is the
reference list of tests (regenerate with `map_tests.py` after tests are added or
removed); `run.sh` re-lists every program it builds and widens the choice when the map
has drifted.

- `run.sh changed [BASE] [--dry-run]` — the tests the files changed since BASE (default:
  merge base with `origin/dev`, plus uncommitted and untracked files) can break. It
  prints the choice and the expected minutes **before** anything runs. A touched library
  crate runs all of its tests plus a core group of every dependent crate; a touched app
  file runs the test modules that use it plus the app's core group. Shared files
  (`Cargo.toml`, `Cargo.lock`, `build.rs`, `scancraft-core`, a file it does not know)
  mean the full suite; only documents touched means nothing runs, and it says so. The
  core group is every test with a saved time ≤ 1 s plus the fastest remaining test of
  each top-level module and of each other program (≤ 10 s), so a behaviour fault in a
  dependent crate is caught by a named test, not only by one smoke test per module.
- `run.sh full [--part K/N] [--check]` — everything `.github/workflows/windows.yml`
  runs. The parts are balanced by the measured times and together hold every test
  exactly once (a self-check proves it against `cargo test -- --list`), so they can run
  on different machines.
- `run.sh real` — the ignored tests on the published scans: a test is selected when
  its ignore reason or its own body names a published variable, and it runs with
  those variables plus whatever the helpers of its own file read. Fetches the sets
  with `tools/testdata/fetch.sh` and sets the variables they need
  (`SCANCRAFT_ALIGN_DATA`, `SCANCRAFT_SCRAPER_DATA`, `SCANCRAFT_USB_DATA`; see
  `testdata/README.md`). A test that skips itself because its data is missing
  counts as **NOT RUN**, never as passed.

One line per group at the end (passed, failed, not run, seconds), the names of failed
tests, and a real exit code; a test program that does not compile, crashes or is killed
counts as failed. `--dry-run` prints only the choice. Rules honoured: always `--release`
and `--skip discovery`; scancraft-splat is built alone with `-j 1`, everything else with
`-j ${SCANCRAFT_TEST_JOBS:-4}`; test programs run one at a time (the
scancraft-driver-revopoint programs and the app share a lock file in the temp folder).

`run.sh` exports `SCANCRAFT_GIT_MARKER=test-run` for its builds: `apps/scancraft/build.rs`
then embeds that fixed name instead of the git commit and watches no git file, so a commit
does not cost an app rebuild (~3 min) inside a test run. Only the script sets the variable;
a normal build and the installer build (`packaging/windows/build_release.ps1`) never see it
and keep the exact commit and dirty flag. Switching between a marker build and a normal
build rebuilds the app once (the embedded value differs).

**When `changed` is enough:** while working, and before pushing a task branch.
**When `full` is due:** before a merge into `dev`, before a build for a user, and after
a merge with conflicts. **`real`** is due whenever the change touches alignment,
tracking or capture code that the published scans exercise.

The proof that `changed` is safe (30 faults injected one at a time, each caught by a
named test and chosen by `changed`; 10 more after the core group was widened) is in
`docs/reports/2026-12-25-test-suite.md`.
