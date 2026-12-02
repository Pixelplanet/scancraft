#!/usr/bin/env bash
# One evaluation pass of the commit checked out here: the synthetic scenes through the app's
# pipeline (synth_eval), Plane Cut, object isolation, and with --real the three Revo scans through
# the app (Make Solid end to end). Writes a compact DIR/summary.json to compare with other runs
# (tools/eval/compare.py). See tools/eval/README.md.
#
#   tools/eval/run.sh --out DIR [--quick | --full] [--real] [--real-align] [--jobs N] [--scenes LIST]
#
#   --out DIR      where the outputs go (outside the repository)
#   --full         every synthetic scene (default)
#   --quick        the multi-pass scenes plus --scenes (fails if the index lists none)
#   --real         also Make Solid end to end on the published Revo scans (tools/testdata/fetch.sh)
#   --real-align   also the four scancraft-align real_data tests and real_data_trim (needs --real's data)
#   --jobs N|auto  scenes evaluated at once (default: auto); `1` for comparable timings
#   --scenes LIST  comma-separated parts of scene names to run (as synth_eval's positional filter)
#
# Runs in bash 3.2 or later: Linux, macOS and Git Bash on Windows (there `python` is enough).
# Builds only what it needs into $CARGO_TARGET_DIR (default $HOME/target) and generates the scenes
# into $SCANCRAFT_SYNTH_DATA (default $HOME/synth) when they are missing. It must run inside the
# worktree of the commit to measure: the commit, the tools and the code are all that worktree's.
set -uo pipefail

usage() {
    sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'
}

die() { echo "run.sh: $*" >&2; exit 2; }

OUT=""
MODE="full"
REAL=0
REAL_ALIGN=0
JOBS="auto"
SCENES=""
while [ $# -gt 0 ]; do
    case "$1" in
        --out) [ $# -ge 2 ] || die "--out needs a folder"; OUT=$2; shift 2 ;;
        --full) MODE="full"; shift ;;
        --quick) MODE="quick"; shift ;;
        --real) REAL=1; shift ;;
        --real-align) REAL=1; REAL_ALIGN=1; shift ;;
        --jobs) [ $# -ge 2 ] || die "--jobs needs a number or auto"; JOBS=$2; shift 2 ;;
        --scenes) [ $# -ge 2 ] || die "--scenes needs a list"; SCENES=$2; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) die "unknown option '$1' (see --help)" ;;
    esac
done
[ -n "$OUT" ] || die "--out DIR is required (see --help)"

case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*) EXE=".exe" ;;
    *) EXE="" ;;
esac

# The interpreter: `python3` on Linux/macOS, `python` in Git Bash on Windows.
PY=$(command -v python3 || command -v python) || die "python3 or python is needed"
if ! command -v cargo >/dev/null 2>&1 && [ -f "$HOME/.cargo/env" ]; then
    # shellcheck disable=SC1090
    . "$HOME/.cargo/env"
fi
command -v cargo >/dev/null 2>&1 || die "cargo is not on PATH"

# --out is resolved before entering the worktree, so a relative path belongs to the caller.
mkdir -p "$OUT" || die "cannot create $OUT"
OUT=$(cd "$OUT" && pwd) || die "cannot resolve $OUT"
ROOT=$(git rev-parse --show-toplevel 2>/dev/null) || die "run this inside a git worktree"
cd "$ROOT" || die "cannot enter $ROOT"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HOME/target}"
SYNTH="${SCANCRAFT_SYNTH_DATA:-$HOME/synth}"
TESTDATA="${SCANCRAFT_TESTDATA:-$HOME/scancraft-testdata}"
case "$OUT" in
    "$ROOT"/*) echo "run.sh: warning: $OUT is inside the repository; evaluation output belongs outside it and off small system drives (AGENTS.md)" >&2 ;;
esac
TOOLS="$ROOT/tools/eval"
BIN="$CARGO_TARGET_DIR/release/examples"

START=$(date +%s)
COMMIT=$(git rev-parse HEAD)
BRANCH=$(git rev-parse --abbrev-ref HEAD)
if [ -n "$(git status --porcelain 2>/dev/null)" ]; then DIRTY=true; else DIRTY=false; fi
UTC=$(date -u +%Y-%m-%dT%H:%M:%SZ)

log() { echo "== $*"; }
seconds_since() { echo $(( $(date +%s) - $1 )); }

# ----------------------------------------------------------------------------- build
log "building the synth examples (target $CARGO_TARGET_DIR)"
if ! cargo build --release -p scancraft-synth --examples -j"$(nproc 2>/dev/null || echo 4)" > "$OUT/build.txt" 2>&1; then
    echo "run.sh: the synth examples did not build (see $OUT/build.txt)" >&2
    tail -20 "$OUT/build.txt" >&2
    exit 1
fi
if [ "$REAL" = "1" ]; then
    log "building the app test binary"
    if ! cargo test -p scancraft --release --no-run -j"$(nproc 2>/dev/null || echo 4)" >> "$OUT/build.txt" 2>&1; then
        echo "run.sh: the app test binary did not build (see $OUT/build.txt)" >&2
        tail -20 "$OUT/build.txt" >&2
        exit 1
    fi
    if [ "$REAL_ALIGN" = "1" ]; then
        cargo test -p scancraft-align --release --test real_data --test real_data_trim --no-run -j"$(nproc 2>/dev/null || echo 4)" >> "$OUT/build.txt" 2>&1 \
            || { echo "run.sh: the real_data tests did not build (see $OUT/build.txt)" >&2; exit 1; }
    fi
fi

# ----------------------------------------------------------------------------- test data
if [ ! -f "$SYNTH/index.json" ]; then
    log "generating the synthetic scenes into $SYNTH (about 2 min)"
    "$BIN/synth_scenes$EXE" "$SYNTH" >> "$OUT/build.txt" 2>&1 \
        || { echo "run.sh: the scenes did not generate (see $OUT/build.txt)" >&2; exit 1; }
else
    # A folder generated before the catalogue grew has no folder for the new scenes, and the
    # tools then silently skip them (a stale folder once made the Plane Cut verdict say "16 of
    # 16" and the alignment tool run the built-in pair only). Add every scene the catalogue has
    # and the folder lacks; generation is deterministic, so the existing scenes stay comparable.
    MISSING=$("$BIN/synth_scenes$EXE" --list | awk '{print $1}' | while read -r name; do [ -f "$SYNTH/$name/truth.json" ] || echo "$name"; done)
    if [ -n "$MISSING" ]; then
        log "adding the scenes the catalogue has and $SYNTH lacks: $(echo "$MISSING" | tr '\n' ' ')"
        for name in $MISSING; do
            "$BIN/synth_scenes$EXE" "$SYNTH" "$name" >> "$OUT/build.txt" 2>&1 \
                || { echo "run.sh: the scene $name did not generate (see $OUT/build.txt)" >&2; exit 1; }
        done
    fi
fi

# The scenes to run: --quick is the multi-pass scenes plus --scenes; --full is all (or --scenes).
FILTER=$SCENES
if [ "$MODE" = "quick" ]; then
    # The multi-pass list decides what --quick runs. Falling back to every scene would turn the
    # pass into a full one while commit.txt still says mode=quick, so refuse instead.
    MULTI=$("$PY" -I "$TOOLS/summary.py" scenes "$SYNTH/index.json") || MULTI=""
    if [ -z "$MULTI" ]; then
        if [ -z "$SCENES" ]; then
            die "--quick found no multi-pass scenes in $SYNTH/index.json; use --full to evaluate every scene"
        fi
        echo "run.sh: warning: --quick found no multi-pass scenes in $SYNTH/index.json; running only --scenes" >&2
    fi
    if [ -n "$MULTI" ] && [ -n "$SCENES" ]; then FILTER="$MULTI,$SCENES"
    elif [ -n "$MULTI" ]; then FILTER=$MULTI
    fi
fi

FAIL=0
note_fail() { FAIL=1; echo "run.sh: $* failed" >&2; }
# Only synth_eval takes --jobs: the other tools finish in well under a minute (2026-11-30,
# measured), so they run one scene at a time (see tools/eval/README.md).

# ----------------------------------------------------------------------------- synth_eval
log "synth_eval ($MODE, --jobs $JOBS)"
T=$(date +%s)
"$BIN/synth_eval$EXE" "$SYNTH" "$OUT/synth_eval" "$FILTER" --truth-isolation --no-align --jobs "$JOBS" > "$OUT/synth_eval.txt" 2>&1 \
    || note_fail "synth_eval"
SYNTH_SECONDS=$(seconds_since "$T")
tail -1 "$OUT/synth_eval.txt" 2>/dev/null | sed 's/^/   /'

# ----------------------------------------------------------------------------- Plane Cut
log "synth_plane_cut"
T=$(date +%s)
"$BIN/synth_plane_cut$EXE" "$SYNTH" "$OUT/plane_cut" "$FILTER" > "$OUT/plane_cut.txt" 2>&1 \
    || note_fail "synth_plane_cut"
PLANE_SECONDS=$(seconds_since "$T")
grep -E "passes pass" "$OUT/plane_cut.txt" 2>/dev/null | tail -1 | sed 's/^/   /'

# ----------------------------------------------------------------------------- alignment direction check
# The scenes tagged align_place / align_refuse are the ones with a known answer for Align All
# (a trimmed rim the seeded reverse ICP has to confirm, and a pair with no right pose it must
# refuse). They are run whatever the filter: the tool is about those scenes only (about a
# minute), and `--quick` must still see them.
if [ -x "$BIN/synth_align_consistency$EXE" ]; then
    log "synth_align_consistency"
    T=$(date +%s)
    "$BIN/synth_align_consistency$EXE" "$SYNTH" "$OUT/align_consistency" align_ > "$OUT/align_consistency.txt" 2>&1 \
        || note_fail "synth_align_consistency"
    ALIGN_SECONDS=$(seconds_since "$T")
    grep -E "of [0-9]+ pass" "$OUT/align_consistency.txt" 2>/dev/null | tail -1 | sed 's/^/   /'
fi

# ----------------------------------------------------------------------------- isolation
if [ -x "$BIN/synth_isolation$EXE" ]; then
    log "synth_isolation"
    T=$(date +%s)
    "$BIN/synth_isolation$EXE" "$SYNTH" "$OUT/isolation" "$FILTER" > "$OUT/isolation.txt" 2>&1 \
        || note_fail "synth_isolation"
    ISOLATION_SECONDS=$(seconds_since "$T")
    # The lowest-share line goes into the tool's file, not its (per-pass) standard output.
    grep "Lowest part-only" "$OUT/isolation/isolation.txt" 2>/dev/null | sed 's/^/   /'
fi

# ----------------------------------------------------------------------------- real scans
if [ "$REAL" = "1" ]; then
    log "fetching the Revo scans (revo-shell-v1)"
    bash "$ROOT/tools/testdata/fetch.sh" --dest "$TESTDATA" revo-shell-v1 > "$OUT/fetch.txt" 2>&1 \
        || note_fail "tools/testdata/fetch.sh"
    export SCANCRAFT_ALIGN_DATA="$TESTDATA/revo-shell-v1/list.txt"
    export SCANCRAFT_SOLID_OUT="$OUT/real"
    rm -rf "$OUT/real"
    log "Make Solid end to end on the Revo scans"
    T=$(date +%s)
    cargo test -p scancraft --release make_solid_of_the_revo_scans -- --ignored --nocapture > "$OUT/real_solid.txt" 2>&1 \
        || note_fail "make_solid_of_the_revo_scans"
    REAL_SECONDS=$(seconds_since "$T")
    grep -E '"genus"|wall_median_mm' "$OUT/real_solid.txt" 2>/dev/null | head -3 | sed 's/^ *//; s/^/   /'
    if [ "$REAL_ALIGN" = "1" ]; then
        log "real_data alignment tests (real_data, real_data_trim)"
        T=$(date +%s)
        cargo test -p scancraft-align --release --test real_data --test real_data_trim -- --ignored --nocapture --test-threads=1 > "$OUT/real_align.txt" 2>&1 \
            || note_fail "real_data"
        REAL_ALIGN_SECONDS=$(seconds_since "$T")
        grep -E "^test result" "$OUT/real_align.txt" 2>/dev/null | sed 's/^/   /'
    fi
fi

TOTAL_SECONDS=$(seconds_since "$START")

# ----------------------------------------------------------------------------- commit.txt + summary
{
    echo "commit=$COMMIT"
    echo "branch=$BRANCH"
    echo "dirty=$DIRTY"
    echo "utc=$UTC"
    echo "mode=$MODE"
    echo "jobs=$JOBS"
    echo "cargo_target_dir=$CARGO_TARGET_DIR"
    echo "synth_data=$SYNTH"
    echo "total_seconds=$TOTAL_SECONDS"
    [ -n "${SYNTH_SECONDS:-}" ] && echo "synth_eval_seconds=$SYNTH_SECONDS"
    [ -n "${PLANE_SECONDS:-}" ] && echo "plane_cut_seconds=$PLANE_SECONDS"
    [ -n "${ALIGN_SECONDS:-}" ] && echo "align_consistency_seconds=$ALIGN_SECONDS"
    [ -n "${ISOLATION_SECONDS:-}" ] && echo "isolation_seconds=$ISOLATION_SECONDS"
    [ -n "${REAL_SECONDS:-}" ] && echo "real_solid_seconds=$REAL_SECONDS"
    [ -n "${REAL_ALIGN_SECONDS:-}" ] && echo "real_align_seconds=$REAL_ALIGN_SECONDS"
} > "$OUT/commit.txt"

"$PY" -I "$TOOLS/summary.py" write "$OUT" || { echo "run.sh: summary.json was not written" >&2; FAIL=1; }

log "done in ${TOTAL_SECONDS} s: $OUT/summary.json"
[ "$FAIL" = "0" ] || { echo "run.sh: some steps failed (see the *.txt in $OUT)" >&2; exit 1; }
exit 0
