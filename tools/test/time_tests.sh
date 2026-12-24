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
#   TIMES_FILE  appended with one line per test:  <test name>\t<seconds>
#               (seconds with 3 decimals; the word "ignored" or "FAILED" instead of
#               a number when the test did not run or failed)
#   PROGRAM     path of the compiled test binary (target/release/deps/<name>-<hash>)
#   PROGRAM_ARGS extra arguments for the harness, e.g. --skip discovery
#
# The script prints to stdout, for the caller to log:
#   # program <path> wall <seconds> exit <code>
#   <the libtest "test result: ..." line>
#
# Notes:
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
raw=$(mktemp "${TMPDIR:-/tmp}/time_tests.XXXXXX") || exit 2

"$program" "$@" --test-threads=1 2>&1 | while IFS= read -r line; do
    line=${line%$'\r'}                       # tolerate CRLF output (Windows binaries)
    case "$line" in
        "test "*" ... ok")
            name=${line#test }; name=${name%" ... ok"}
            if [ -n "${EPOCHREALTIME:-}" ]; then now=$EPOCHREALTIME; else now=$(date +%s.%N); fi
            printf '%s\t%s\n' "$name" "$now" >> "$raw"
            ;;
        "test "*" ... ignored")
            name=${line#test }; name=${name%" ... ignored"}
            printf '%s\tignored\n' "$name" >> "$raw"
            ;;
        "test "*" ... FAILED")
            name=${line#test }; name=${name%" ... FAILED"}
            printf '%s\tFAILED\n' "$name" >> "$raw"
            ;;
        "test result:"*)
            printf '%s\n' "$line"
            ;;
    esac
done
rc=${PIPESTATUS[0]}

# Turn the end-timestamps into per-test durations (first stamp = program start).
awk -v start="$start" -v out="$times_file" '
    BEGIN { prev = start + 0 }
    $2 == "ignored" || $2 == "FAILED" { print $1 "\t" $2 >> out; next }
    { t = $2 + 0; printf "%s\t%.3f\n", $1, t - prev >> out; prev = t }
' "$raw"
rm -f "$raw"

end=$(date +%s.%N)
wall=$(awk -v a="$start" -v b="$end" 'BEGIN { printf "%.3f", b - a }')
echo "# program $program wall $wall exit $rc"
exit "$rc"
