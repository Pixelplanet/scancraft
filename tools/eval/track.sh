#!/usr/bin/env bash
# Tracking benchmark of the commit checked out here: every tracking mode on simulated passes with
# sensor noise, scored against the simulator's exact truth. Writes DIR/track.json, which
# tools/eval/track_compare.py compares with other runs. See tools/eval/TRACKING.md.
#
#   tools/eval/track.sh --out DIR [--full | --quick | --cases A,B] [--jobs N] [--seed N]
#                       [--fault NAME] [--tune SPEC] [--trace]
#   tools/eval/track.sh --out DIR --self-check [--jobs N] [--seed N]
#   tools/eval/track.sh --list
#
#   --out DIR      where the results go (outside the repository)
#   --full         every case (default)
#   --quick        a few cases of every mode
#   --cases LIST   only these cases, comma-separated (--list names them)
#   --jobs N       cases run at once (default: all cores); `1` for comparable times
#   --seed N       seed of the noise (default 1)
#   --fault NAME   deliberately worse settings, to see that the benchmark notices
#   --tune SPEC    options of the colour + geometry fit, e.g. anchor,edge
#   --trace        also one CSV per case with a line per frame (DIR/trace)
#   --self-check   baseline and deliberately worse settings: fails unless each one is noticed
#
# Runs in bash 3.2 or later: Linux, macOS and Git Bash on Windows (there `python` is enough).
# Builds into $CARGO_TARGET_DIR (default $HOME/target; with the worktree's name added if another
# worktree already uses that folder). Must run inside the worktree to measure.
set -uo pipefail

usage() { sed -n '2,24p' "$0" | sed 's/^# \{0,1\}//'; }
die() { echo "track.sh: $*" >&2; exit 2; }

OUT="" MODE="full" CASES="" JOBS="" SEED="1" FAULT="" TUNE="" TRACE=0 SELF=0 LIST=0
while [ $# -gt 0 ]; do
    case "$1" in
        --out) [ $# -ge 2 ] || die "--out needs a folder"; OUT=$2; shift 2 ;;
        --full) MODE="full"; shift ;;
        --quick) MODE="quick"; shift ;;
        --cases) [ $# -ge 2 ] || die "--cases needs a list"; CASES=$2; shift 2 ;;
        --jobs) [ $# -ge 2 ] || die "--jobs needs a number"; JOBS=$2; shift 2 ;;
        --seed) [ $# -ge 2 ] || die "--seed needs a number"; SEED=$2; shift 2 ;;
        --fault) [ $# -ge 2 ] || die "--fault needs a name"; FAULT=$2; shift 2 ;;
        --tune) [ $# -ge 2 ] || die "--tune needs options"; TUNE=$2; shift 2 ;;
        --trace) TRACE=1; shift ;;
        --self-check) SELF=1; shift ;;
        --list) LIST=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) die "unknown option '$1' (see --help)" ;;
    esac
done
[ -n "$OUT" ] || [ "$LIST" = "1" ] || die "--out DIR is required (see --help)"
if [ "$SELF" = "1" ] && [ -n "$CASES$FAULT$TUNE" ]; then die "--self-check chooses its own cases and faults"; fi

case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*) EXE=".exe" ;;
    *) EXE="" ;;
esac

# --out is resolved before entering the worktree, so a relative path belongs to the caller.
if [ -n "$OUT" ]; then
    mkdir -p "$OUT" || die "cannot create $OUT"
    OUT=$(cd "$OUT" && pwd) || die "cannot resolve $OUT"
fi
ROOT=$(git rev-parse --show-toplevel 2>/dev/null) || die "run this inside a git worktree"
cd "$ROOT" || die "cannot enter $ROOT"
case "$OUT/" in
    "$ROOT"/*) die "$OUT is inside the repository; results belong outside it (AGENTS.md)" ;;
esac
# A result of an earlier run must not pass for this one's, not even if the build fails below.
if [ "$SELF$LIST" = "00" ]; then rm -f "$OUT/track.json" || die "cannot remove the old $OUT/track.json"; fi

PY=$(command -v python3 || command -v python) || die "python3 or python is needed"
if ! command -v cargo >/dev/null 2>&1 && [ -f "$HOME/.cargo/env" ]; then
    # shellcheck disable=SC1090,SC1091
    . "$HOME/.cargo/env"
fi
command -v cargo >/dev/null 2>&1 || die "cargo is not on PATH"

export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/target}"
# Cargo takes the crates another worktree left in a target folder for this one's when they are newer:
# the benchmark would measure a mixture of two commits. So each worktree gets a folder of its own.
OWNER="$CARGO_TARGET_DIR/track-bench-worktree.txt"
if [ -f "$OWNER" ] && [ "$(cat "$OWNER")" != "$ROOT" ]; then
    CARGO_TARGET_DIR="$CARGO_TARGET_DIR-$(basename "$ROOT")"
    OWNER="$CARGO_TARGET_DIR/track-bench-worktree.txt"
    if [ -f "$OWNER" ] && [ "$(cat "$OWNER")" != "$ROOT" ]; then die "$CARGO_TARGET_DIR belongs to another worktree; set CARGO_TARGET_DIR"; fi
fi
mkdir -p "$CARGO_TARGET_DIR" || die "cannot create $CARGO_TARGET_DIR"
echo "$ROOT" > "$OWNER"

# The laser, marker and tracker code reads some SCANCRAFT_* variables: none may change a result.
for name in $(env | sed -n 's/^\(SCANCRAFT_[A-Za-z0-9_]*\)=.*/\1/p'); do unset "$name"; done

TRACK_BENCH_COMMIT=$(git rev-parse HEAD)
if [ -n "$(git status --porcelain --untracked-files=no 2>/dev/null)" ]; then TRACK_BENCH_DIRTY=true; else TRACK_BENCH_DIRTY=false; fi
export TRACK_BENCH_COMMIT TRACK_BENCH_DIRTY

log() { echo "== $*"; }

# ----------------------------------------------------------------------------- build
# The colour + geometry options exist only on newer commits: naming them needs a compile switch.
CFG=""
if grep -q 'pub colour_geometry:' crates/scancraft-pipeline/src/lib.rs; then CFG="--cfg colour_geometry"; fi
if [ -n "$TUNE" ] && [ -z "$CFG" ]; then die "--tune: this commit has no colour + geometry options"; fi
# The still-background notice on every pass it applies to, to measure its false alarms.
if grep -q 'pub still_background:' crates/scancraft-pipeline/src/lib.rs; then CFG="$CFG --cfg still_background"; fi
BUILD_LOG=${OUT:+$OUT/build.txt}
BUILD_LOG=${BUILD_LOG:-/dev/null}
[ "$LIST" = "1" ] || log "building track_bench (target $CARGO_TARGET_DIR)"
# shellcheck disable=SC2086
if ! cargo rustc --release -p scancraft-pipeline --example track_bench -- $CFG > "$BUILD_LOG" 2>&1; then
    echo "track.sh: track_bench did not build (see $BUILD_LOG)" >&2
    tail -20 "$BUILD_LOG" >&2
    exit 1
fi
BIN="$CARGO_TARGET_DIR/release/examples/track_bench$EXE"
if [ "$LIST" = "1" ]; then exec "$BIN" --list; fi

# bench DIR [options]: one run into DIR/track.json.
bench() {
    local dir=$1
    shift
    mkdir -p "$dir" || return 2
    rm -f "$dir/track.json" || return 2
    if [ "$TRACE" = "1" ]; then set -- "$@" --trace "$dir/trace"; fi
    if [ -n "$JOBS" ]; then set -- "$@" --jobs "$JOBS"; fi
    "$BIN" --out "$dir/track.json" --seed "$SEED" "$@"
}

if [ "$SELF" = "0" ]; then
    set --
    if [ -n "$CASES" ]; then set -- "$@" --cases "$CASES"; elif [ "$MODE" = "quick" ]; then set -- "$@" --quick; fi
    if [ -n "$FAULT" ]; then set -- "$@" --fault "$FAULT"; fi
    if [ -n "$TUNE" ]; then set -- "$@" --tune "$TUNE"; fi
    log "running at $(git rev-parse --short HEAD)"
    bench "$OUT" "$@"
    CODE=$?
    [ -f "$OUT/track.json" ] && log "results in $OUT/track.json"
    exit $CODE
fi

# ----------------------------------------------------------------------------- self-check
# `sightings-control` replaces the marker tracker as `first-sighting` does, but with the default
# setting: it must change nothing.
FAILED=0
group() { # NAME CASES FAULT...: the baseline and each fault on the same cases
    local name=$1 cases=$2 fault code
    shift 2
    log "$name: baseline on $cases"
    bench "$OUT/$name-base" --cases "$cases" || die "the baseline failed"
    for fault in "$@"; do
        log "$name: $fault"
        bench "$OUT/$fault" --cases "$cases" --fault "$fault" || die "the run with $fault failed"
        "$PY" -I tools/eval/track_compare.py "$OUT/$name-base" "$OUT/$fault" > "$OUT/$fault/compare.md"
        code=$?
        sed -n '/^### Worse/,/^### Better/p' "$OUT/$fault/compare.md" | sed '1,2d;$d'
        tail -1 "$OUT/$fault/compare.md"
        if [ "$fault" = "sightings-control" ]; then
            if [ $code -ne 0 ] || ! grep -q "^All [0-9]* cases have exactly the same quality numbers" "$OUT/$fault/compare.md"; then
                echo "NOT IDENTICAL: replacing the marker tracker alone already changes the result"
                FAILED=1
            fi
        # A crossed quality limit counts, a case without a result does not.
        elif [ $code -ne 1 ] || ! tail -1 "$OUT/$fault/compare.md" | grep -q "WORSE ([1-9][0-9]* limits crossed, 0 cases missing)"; then
            echo "NOT NOTICED: $fault"
            FAILED=1
        fi
    done
}
group feature feature-table-fast,feature-knock visibility-off loose-relock coarse-fit
group marker marker-table-normal,global-build-table-normal sightings-control first-sighting late-markers
# (The switch that takes the turntable plane away is as old as the colour + geometry options.)
if [ -n "$CFG" ]; then
    group crop global-captured-table-normal no-plane
else
    log "no-plane left out: this commit cannot switch the turntable plane off"
fi
"$PY" -I tools/eval/track_compare.py --self-test > "$OUT/compare-self-test.txt" || { cat "$OUT/compare-self-test.txt"; FAILED=1; }
if [ "$FAILED" != "0" ]; then log "self-check FAILED"; exit 1; fi
log "self-check passed: every fault is noticed"
