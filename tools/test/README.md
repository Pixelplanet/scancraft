# tools/test — test-suite timing helpers

Helpers and raw data for measuring what the test suite costs, so that after a change only
what the change can break has to run (see `docs/reports/2026-12-25-test-suite.md`).

## Files

- `time_tests.sh` — times every single test of one compiled libtest program.
- `test-times-2026-12-25.txt` — raw per-test times of the whole workspace, measured on
  2026-12-24/25 (Linux, 4 CPUs, release build). One line per test:
  `<test name>\t<seconds>` (3 decimals), or `<test name>\tignored` / `<test name>\tFAILED`.
  Sorted by test name (`LC_ALL=C sort`). A name can appear once per test program that
  contains it; the report says which program each name belongs to.

## How the times were measured

Stable Rust has no per-test timing (`--report-time` needs nightly), and `cargo nextest`
was not used because it runs every test in its own process, which changes how this
suite behaves (shared temp files, the scanner lock, in-process state). Instead:

1. Build everything once: `cargo test --release --no-run --workspace -j 4`
   (on an 8 GB machine the heavy `scancraft-splat` targets need `-j 1`, see the report).
2. For each compiled test program (`target/release/deps/<name>-<hash>`):
   `tools/test/time_tests.sh TIMES_FILE PROGRAM --skip discovery`
   The script runs the program with `--test-threads=1` and stamps every finished
   `test <name> ... ok` line; the difference between two stamps is that test's
   wall-clock seconds. Stamping uses a bash `while read` loop with `$EPOCHREALTIME`
   (fallback: one `date +%s.%N` per line). An awk-based stamper was tried first and
   rejected: awk buffers pipe input while it also runs `date` via `cmd | getline`,
   which destroys the timing.
3. Programs ran one at a time per lane, up to 3 lanes side by side on 4 CPUs, except
   `scancraft-driver-revopoint`, whose programs always ran alone and sequentially
   (they share the temp-file lock `scancraft-scanner.lock` with each other and with
   some app tests). The 50 slowest tests were re-measured alone afterwards.

Always pass `--skip discovery` (those tests send network packets) and read the real
exit code plus the `test result:` line — a pipe hides the exit code, the script
reports it via `PIPESTATUS`.

## Portability

`time_tests.sh` runs in Git Bash on Windows and in Linux: bash + awk + date only,
no GNU-only tools beyond what Git Bash ships. Keep it LF (`.gitattributes` enforces
that for `*.sh`); it strips `\r` from the program output, so CRLF-printing Windows
binaries are handled. Quote paths — they can contain spaces.
