#!/usr/bin/env bash
# Time every single test of one compiled libtest program, one test at a time.
#
# Stable Rust has no per-test timing output (`--report-time` needs nightly), so this
# script runs the program with `--test-threads=1` and stamps every finished
# "test <name> ... ok" line; the difference to the previous stamp is that test's
# wall-clock seconds. A bash `while read` loop is used on purpose: awk buffers pipe
# input when it also runs `date` via `cmd | getline`, which destroys the timing.
# Works in Git Bash on Windows and in Linux (bash + awk + date only; no GNU-only
# tools beyond what Git Bash ships).
#
# Usage:
#   tools/test/time_tests.sh TIMES_FILE PROGRAM [PROGRAM_ARGS...]
#
#   TIMES_FILE  appended line by line, while the program runs, with one line per
#               test:  <test name>\t<seconds>
#               (seconds with 3 decimals; the word "ignored" when the test did not run,
#               or "FAILED:<seconds>" when it failed — the failed test's own time is
#               stamped too, so it is not added to the next test's measurement)
#   PROGRAM     path of the compiled test binary (target/release/deps/<name>-<hash>)
#   PROGRAM_ARGS extra arguments for the harness, e.g. --skip discovery
#
# The script prints to stdout, for the caller to log:
#   # program <path> wall <seconds> exit <code>
#   <the libtest "test result: ..." line>
#
# Notes:
# - Run it the way `cargo test` runs the binary: working directory = the package
#   root, stdin from /dev/null (a test must never inherit the caller's stdin).
# - The first test's time includes process start-up (a few ms to ~100 ms).
# - Keep this file LF (see .gitattributes); CRLF would break Git Bash.
# - The program's own exit code is reported via PIPESTATUS, not hidden by the pipe.
# - Windows binaries print CRLF; the \r is stripped before matching.
# - Timestamps come from bash's $EPOCHREALTIME (microseconds, no fork per line);
#   on a bash without it (pre-5.0) it falls back to one `date +%s.%N` per line.

set -u

if [ "$#" -lt 2 ]; then
    echo "usage: $0 TIMES_FILE PROGRAM [PROGRAM_ARGS...]" >&2
    exit 2
fi

times_file=$1
shift
program=$1
shift

start=$(date +%s.%N)
prev=$start

"$program" "$@" --test-threads=1 < /dev/null 2>&1 | while IFS= read -r line; do
    line=${line%$'\r'}                       # tolerate CRLF output (Windows binaries)
    case "$line" in
        "test "*" ... ok")
            name=${line#test }; name=${name%" ... ok"}
            if [ -n "${EPOCHREALTIME:-}" ]; then now=$EPOCHREALTIME; else now=$(date +%s.%N); fi
            awk -v n="$name" -v a="$prev" -v b="$now" -v out="$times_file" \
                'BEGIN { printf "%s\t%.3f\n", n, b - a >> out }'
            prev=$now
            ;;
        "test "*" ... ignored"*)
            # libtest prints "test <name> ... ignored" and, for #[ignore = "reason"],
            # "test <name> ... ignored, <reason>" — both end up here.
            name=${line#test }; name=${name%%" ... ignored"*}
            printf '%s\tignored\n' "$name" >> "$times_file"
            ;;
        "test "*" ... FAILED")
            name=${line#test }; name=${name%" ... FAILED"}
            if [ -n "${EPOCHREALTIME:-}" ]; then now=$EPOCHREALTIME; else now=$(date +%s.%N); fi
            # Stamp the failed test's own seconds (FAILED:<s>) and advance prev, or its
            # time would be added to the next test's measurement.
            awk -v n="$name" -v a="$prev" -v b="$now" -v out="$times_file" \
                'BEGIN { printf "%s\tFAILED:%.3f\n", n, b - a >> out }'
            prev=$now
            ;;
        "test result:"*)
            printf '%s\n' "$line"
            ;;
    esac
done
rc=${PIPESTATUS[0]}

end=$(date +%s.%N)
wall=$(awk -v a="$start" -v b="$end" 'BEGIN { printf "%.3f", b - a }')
echo "# program $program wall $wall exit $rc"
exit "$rc"
