#!/usr/bin/env bash
# run.sh — run only what a change can break, the full suite in balanced parts, or the
# real-data tests. See tools/test/README.md and docs/reports/2026-12-25-test-suite.md.
#
#   tools/test/run.sh changed [BASE] [--dry-run]
#       Tests that the files changed since BASE (default: merge base with origin/dev,
#       plus uncommitted and untracked files) can break. Prints the choice and the
#       expected minutes before it runs.
#   tools/test/run.sh full [--part K/N] [--check] [--parts N] [--dry-run]
#       Everything .github/workflows/windows.yml runs. --part K/N runs one balanced
#       part (parts together hold every test exactly once); --check builds everything
#       and proves the map and the part assignment against a fresh `cargo test -- --list`.
#   tools/test/run.sh real [--dry-run]
#       The ignored tests on the published scans (fetches the sets, sets the variables).
#       A test that skips itself because its data is missing counts as NOT RUN.
#
# Rules honoured here: always --release and --skip discovery; scancraft-splat is built
# alone with -j 1, everything else with -j ${SCANCRAFT_TEST_JOBS:-4}; test programs run
# one at a time (the scancraft-driver-revopoint programs and the app share a lock file
# in the temp folder, so they must never run side by side); a program that does not
# compile, crashes or is killed counts as failed; the real exit code is read directly
# (output goes to a file, never through a pipe). An expected test that never reports
# counts as NOT RUN and fails the run; in a whole-program run the names --skip discovery
# filters out are not expected (they can never report there), while selected runs still
# pass them via --exact, which libtest exempts from --skip, so they run when chosen.
#
# Works in Git Bash on Windows and in Linux: bash + awk + date + python3 (the same
# Python tools/eval needs). Keep this file LF (see .gitattributes); quote paths.

set -u

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$repo" || exit 1
PY=${PYTHON:-python3}
PLAN="$repo/tools/test/plan.py"
MAP=$(ls tools/test/test-map-*.txt 2>/dev/null | sort | tail -1)
JOBS=${SCANCRAFT_TEST_JOBS:-4}
CHUNK=${SCANCRAFT_TEST_CHUNK:-40}

if [ -z "${MAP:-}" ]; then
    echo "run.sh: no tools/test/test-map-*.txt found; run tools/test/map_tests.py first" >&2
    exit 2
fi

usage() {
    sed -n '2,20s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"
}

mode=${1:-}
[ -n "$mode" ] || { usage; exit 2; }
shift

dry_run=0 part="" check=0 parts=4 base="" positional=""
while [ $# -gt 0 ]; do
    case "$1" in
        --dry-run) dry_run=1 ;;
        --part) [ $# -ge 2 ] || { echo "--part needs K/N" >&2; exit 2; }; part=$2; shift ;;
        --part=*) part=${1#--part=} ;;
        --check) check=1 ;;
        --parts) [ $# -ge 2 ] || { echo "--parts needs N" >&2; exit 2; }; parts=$2; shift ;;
        --parts=*) parts=${1#--parts=} ;;
        --base) [ $# -ge 2 ] || { echo "--base needs a ref" >&2; exit 2; }; base=$2; shift ;;
        --base=*) base=${1#--base=} ;;
        -h|--help) usage; exit 0 ;;
        -*) echo "run.sh: unknown option $1" >&2; exit 2 ;;
        *) positional=$1 ;;
    esac
    shift
done

tmp=$(mktemp -d "${TMPDIR:-/tmp}/scancraft-run.XXXXXX") || exit 1
trap 'rm -rf "$tmp"' EXIT

now() { date +%s.%N; }
elapsed() { awk -v a="$1" -v b="$2" 'BEGIN { printf "%.1f", b - a }'; }

# ---------------------------------------------------------------- the plan
case "$mode" in
    changed)
        if [ -z "$base" ]; then base=$positional; fi
        if [ -z "$base" ]; then
            git fetch origin dev --quiet 2>/dev/null || true
            if git rev-parse --verify origin/dev >/dev/null 2>&1; then
                base=$(git merge-base HEAD origin/dev 2>/dev/null)
            elif git rev-parse --verify dev >/dev/null 2>&1; then
                base=$(git merge-base HEAD dev 2>/dev/null)
            fi
            if [ -z "${base:-}" ]; then
                echo "run.sh: cannot find a merge base with origin/dev; pass BASE explicitly" >&2
                exit 2
            fi
        fi
        git rev-parse --verify "$base" >/dev/null 2>&1 || { echo "run.sh: bad base '$base'" >&2; exit 2; }
        : > "$tmp/touched.z"
        git diff --name-only -z "$base" -- >> "$tmp/touched.z" 2>/dev/null
        git ls-files --others --exclude-standard -z >> "$tmp/touched.z" 2>/dev/null
        tr '\0' '\n' < "$tmp/touched.z" | sed 's/\r$//' | sort -u > "$tmp/touched.txt"
        echo "base: $base ($(git log -1 --format=%h "$base" 2>/dev/null)); touched files:"
        sed 's/^/  /' "$tmp/touched.txt"
        "$PY" "$PLAN" changed --root "$repo" --map "$MAP" --touched "$tmp/touched.txt" \
            > "$tmp/plan.txt" || { echo "run.sh: planning failed" >&2; exit 2; }
        ;;
    full)
        if [ "$check" = 1 ]; then
            "$PY" "$PLAN" full --root "$repo" --map "$MAP" > "$tmp/plan.txt" \
                || { echo "run.sh: planning failed" >&2; exit 2; }
        else
            extra=""
            [ -n "$part" ] && extra="--part $part"
            "$PY" "$PLAN" full --root "$repo" --map "$MAP" $extra > "$tmp/plan.txt" \
                || { echo "run.sh: planning failed" >&2; exit 2; }
        fi
        ;;
    real)
        "$PY" "$PLAN" real --root "$repo" --map "$MAP" > "$tmp/plan.txt" \
            || { echo "run.sh: planning failed" >&2; exit 2; }
        ;;
    *)
        echo "run.sh: unknown mode '$mode' (changed|full|real)" >&2
        usage
        exit 2
        ;;
esac

# ---------------------------------------------------------------- print the choice
echo
echo "=== the choice (before anything runs) ==="
"$PY" "$PLAN" pretty --plan "$tmp/plan.txt"
echo "=========================================="
echo
if [ "$dry_run" = 1 ]; then
    echo "dry run: nothing built, nothing run"
    exit 0
fi

decision=$(awk -F'\t' '$1=="DECISION" {print $2; exit}' "$tmp/plan.txt")
if [ "$decision" = "none" ]; then
    echo "nothing to run"
    exit 0
fi

# Test builds embed a fixed marker instead of the git commit and watch no git file
# (apps/scancraft/build.rs reads SCANCRAFT_GIT_MARKER): a commit must not cost an app
# rebuild inside a test run. Only this script sets the variable; a normal build and the
# installer build never see it and keep the exact commit and dirty flag.
export SCANCRAFT_GIT_MARKER=${SCANCRAFT_GIT_MARKER:-test-run}
echo "env: SCANCRAFT_GIT_MARKER=$SCANCRAFT_GIT_MARKER (test builds embed a fixed marker, not the commit; apps/scancraft/build.rs)"

# ---------------------------------------------------------------- fetch + env (real)
dest=${SCANCRAFT_TESTDATA:-"$HOME/scancraft-testdata"}
fetch_sets=$(awk -F'\t' '$1=="FETCH" {print $2}' "$tmp/plan.txt")
if [ -n "$fetch_sets" ]; then
    echo "fetching test data sets into $dest: $fetch_sets"
    # shellcheck disable=SC2086
    tools/testdata/fetch.sh --dest "$dest" $fetch_sets || \
        echo "run.sh: WARNING: fetch failed; the tests will count as NOT RUN" >&2
fi
while IFS=$'\t' read -r var rel; do
    [ -n "$var" ] || continue
    echo "env: $var=$dest/${rel%/}"
    export "$var=$dest/${rel%/}"
done < <(awk -F'\t' '$1=="ENV" {print $2 "\t" $3}' "$tmp/plan.txt")

# ---------------------------------------------------------------- build
: > "$tmp/execs.txt"
: > "$tmp/build-failed.txt"
t0=$(now)
while IFS=$'\t' read -r tag pkg flags; do
    [ "$tag" = BUILD ] || continue
    j=$JOBS
    [ "$pkg" = scancraft-splat ] && j=1
    echo "=== build $pkg (-j $j): cargo test --release --no-run --locked -p $pkg $flags ==="
    bstart=$(now)
    cargo test --release --no-run --locked -p "$pkg" $flags -j "$j" \
        --message-format json > "$tmp/build-$pkg.json" 2> "$tmp/build-$pkg.err"
    rc=$?
    bend=$(now)
    echo "=== build $pkg rc=$rc ($(elapsed "$bstart" "$bend")s) ==="
    if [ $rc -ne 0 ]; then
        echo "$pkg" >> "$tmp/build-failed.txt"
        echo "run.sh: BUILD FAILED for $pkg (counts as failed); tail of the log:" >&2
        tail -5 "$tmp/build-$pkg.err" >&2
    else
        "$PY" "$PLAN" executables --log "$tmp/build-$pkg.json" >> "$tmp/execs.txt"
    fi
done < "$tmp/plan.txt"

find_exe() { # package target -> executable (last wins)
    awk -F'\t' -v p="$1" -v t="$2" '$1==p && $2==t {e=$4} END {if (e) print e}' "$tmp/execs.txt"
}

pkg_dir_of() { # package target -> package dir (repo-relative)
    awk -F'\t' -v p="$1" -v t="$2" '$1=="PROGRAM" && $2==p && $3==t {print $6; exit}' "$tmp/plan.txt"
}

build_failed() { grep -qx "$1" "$tmp/build-failed.txt" 2>/dev/null; }

if [ "$mode" = full ] && [ "$check" = 1 ]; then
    echo "=== full --check: listing every program ==="
    mkdir -p "$tmp/lists"
    while IFS=$'\t' read -r tag pkg target kind rootfile pkgdir; do
        [ "$tag" = PROGRAM ] || continue
        exe=$(find_exe "$pkg" "$target")
        if [ -z "$exe" ]; then
            echo "run.sh: WARNING: no executable for $pkg/$target"
            continue
        fi
        (cd "$repo/$pkgdir" && "$exe" --list </dev/null > "$tmp/l1" 2>/dev/null)
        (cd "$repo/$pkgdir" && "$exe" --list --ignored </dev/null > "$tmp/l2" 2>/dev/null)
        "$PY" "$PLAN" names --root "$repo" --list "$tmp/l1" > "$tmp/l1n"
        "$PY" "$PLAN" names --root "$repo" --list "$tmp/l2" > "$tmp/l2n"
        cat "$tmp/l1n" "$tmp/l2n" | sort -u > "$tmp/lists/${pkg}__${target}.list"
        echo "listed $pkg/$target: $(wc -l < "$tmp/lists/${pkg}__${target}.list") tests"
    done < "$tmp/plan.txt"
    "$PY" "$PLAN" check --root "$repo" --map "$MAP" --lists "$tmp/lists" --parts "$parts"
    exit $?
fi

# ---------------------------------------------------------------- result table
# one line per finished run: gid \t passed \t failed \t notrun \t seconds \t failed names \t notrun names
: > "$tmp/rectable.txt"

record() { # gid passed failed notrun seconds failednames notrunnames
    # "-" stands for an empty name list: the summary reads this file with IFS=tab, and
    # bash collapses consecutive IFS whitespace, so an empty field would shift the notrun
    # names one column left and the summary would print them under FAILED:.
    printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$1" "$2" "$3" "$4" "$5" "${6:--}" "${7:--}" >> "$tmp/rectable.txt"
}

# ---------------------------------------------------------------- script self-tests
while IFS=$'\t' read -r tag gid; do
    [ "$tag" = SCRIPT ] || continue
    echo "=== script self-tests (group $gid) ==="
    sstart=$(now)
    "$PY" "$repo/tools/test/test_plan.py" > "$tmp/script-$gid.log" 2>&1
    rc=$?
    send=$(now)
    if [ $rc -eq 0 ]; then
        record "$gid" 1 0 0 "$(elapsed "$sstart" "$send")" "" ""
        echo "script self-tests: ok ($(elapsed "$sstart" "$send")s)"
    else
        record "$gid" 0 1 0 "$(elapsed "$sstart" "$send")" "test_plan.py" ""
        echo "script self-tests: FAILED (rc=$rc); see $tmp/script-$gid.log" >&2
        tail -20 "$tmp/script-$gid.log" >&2
    fi
done < "$tmp/plan.txt"

# ---------------------------------------------------------------- run the programs
# expected test names of one (gid, package, target): TEST lines with status != ignored
expected_names() { # gid pkg target -> names file
    awk -F'\t' -v g="$1" -v p="$2" -v t="$3" \
        '$1=="TEST" && $2==g && $3==p && $4==t && $6!="ignored" {print $5}' "$tmp/plan.txt" \
        | sort -u > "$tmp/exp-$1-$2-$3.txt"
    echo "$tmp/exp-$1-$2-$3.txt"
}

run_one_program() { # gid pkg target mode
    local gid=$1 pkg=$2 target=$3 mode=$4
    local exe pkgdir out start end rc
    exe=$(find_exe "$pkg" "$target")
    if [ -z "$exe" ]; then
        if build_failed "$pkg"; then
            echo "group $gid: $pkg/$target not run (build failed)"
            record "$gid" 0 1 0 0 "build-failed:$pkg" ""
        else
            echo "group $gid: $pkg/$target not run (no executable found)"
            record "$gid" 0 1 0 0 "no-executable:$pkg/$target" ""
        fi
        return
    fi
    pkgdir=$(pkg_dir_of "$pkg" "$target")
    [ -n "$pkgdir" ] || pkgdir="."
    out="$tmp/out-$gid-$pkg-$target.log"
    : > "$out"

    # drift check: re-list the program and compare with the map.
    # The captures are cleaned to bare test names (libtest prints '<name>: test' plus a
    # summary line); plan.py drift/check also parse the raw form, but the bash comm below
    # needs clean names.
    (cd "$repo/$pkgdir" && "$exe" --list </dev/null > "$tmp/rawlist-$$.txt" 2>/dev/null)
    "$PY" "$PLAN" names --root "$repo" --list "$tmp/rawlist-$$.txt" > "$tmp/list-$pkg-$target.txt"
    (cd "$repo/$pkgdir" && "$exe" --list --ignored </dev/null > "$tmp/rawlistign-$$.txt" 2>/dev/null)
    "$PY" "$PLAN" names --root "$repo" --list "$tmp/rawlistign-$$.txt" > "$tmp/listign-$pkg-$target.txt"
    local drift
    drift=$("$PY" "$PLAN" drift --root "$repo" --map "$MAP" --package "$pkg" --target "$target" \
        --list "$tmp/list-$pkg-$target.txt")
    local extra missing
    extra=$(printf '%s\n' "$drift" | awk -F'\t' '$1=="EXTRA" {print $2}')
    missing=$(printf '%s\n' "$drift" | awk -F'\t' '$1=="MISSING" {print $2}')
    if [ -n "$extra" ]; then
        echo "run.sh: WARNING: $pkg/$target has tests the map does not know; running the whole program:"
        printf '  %s\n' $extra
        mode=whole
    fi
    if [ -n "$missing" ]; then
        echo "run.sh: WARNING: $pkg/$target lost tests since the map was written:"
        printf '  %s\n' $missing
    fi

    local expfile
    expfile=$(expected_names "$gid" "$pkg" "$target")
    if [ "$mode" = whole ] && [ -n "$extra" ]; then
        # expected = everything the binary lists, minus the ignored ones
        cat "$tmp/list-$pkg-$target.txt" "$tmp/listign-$pkg-$target.txt" 2>/dev/null | sort -u \
            > "$tmp/all-$pkg-$target.txt"
        comm -23 "$tmp/all-$pkg-$target.txt" <(sort -u "$tmp/listign-$pkg-$target.txt") > "$expfile"
    fi
    if [ "$mode" = whole ]; then
        # A whole-program run passes no names, so --skip discovery really filters those
        # tests out: they can never report and are not expected (without this every
        # complete run counted them NOT RUN and exited 1). Selected runs pass names via
        # --exact, which libtest exempts from --skip (proven: --skip discovery --exact
        # <discovery-test> runs it), so they still run there and stay expected.
        grep -v "discovery" "$expfile" > "$expfile.run" || true
        mv "$expfile.run" "$expfile"
    fi

    start=$(now)
    rc=0
    if [ "$mode" = whole ]; then
        echo "--- run $pkg/$target (whole program) ---"
        (cd "$repo/$pkgdir" && "$exe" --skip discovery </dev/null >>"$out" 2>&1)
        rc=$?
    else
        # chunked exact-name filters
        local names=() chunk=() i=0
        while IFS= read -r n; do
            names+=("$n")
        done < "$expfile"
        echo "--- run $pkg/$target (${#names[@]} selected tests) ---"
        if [ ${#names[@]} -eq 0 ]; then
            echo "run.sh: WARNING: $pkg/$target: no expected tests (map drift?)"
        fi
        for n in ${names[@]+"${names[@]}"}; do
            chunk+=("$n")
            i=$((i + 1))
            if [ $((i % CHUNK)) -eq 0 ]; then
                (cd "$repo/$pkgdir" && "$exe" --skip discovery --exact "${chunk[@]}" </dev/null >>"$out" 2>&1)
                [ $? -ne 0 ] && rc=1
                chunk=()
            fi
        done
        if [ ${#chunk[@]} -gt 0 ]; then
            (cd "$repo/$pkgdir" && "$exe" --skip discovery --exact "${chunk[@]}" </dev/null >>"$out" 2>&1)
            [ $? -ne 0 ] && rc=1
        fi
    fi
    end=$(now)

    # parse the output
    local passed=0 failed=0 notrun=0 seen="$tmp/seen-$gid-$pkg-$target.txt"
    : > "$seen"
    local failednames="" notrunnames="" line name
    while IFS= read -r line; do
        line=${line%$'\r'}
        case "$line" in
            "test "*" ... ok")
                name=${line#test }; name=${name%" ... ok"}
                echo "$name" >> "$seen" ;;
            "test "*" ... FAILED")
                name=${line#test }; name=${name%" ... FAILED"}
                echo "$name" >> "$seen"
                failednames="$failednames $name" ;;
            "test "*" ... ignored"*)
                name=${line#test }; name=${name%%" ... ignored"*}
                echo "$name" >> "$seen" ;;
        esac
    done < "$out"
    sort -u "$seen" -o "$seen"
    # counts from the result lines (summed over chunks)
    passed=$(grep -a "^test result:" "$out" | grep -oE '[0-9]+ passed' | grep -oE '^[0-9]+' | awk '{s+=$1} END {print s+0}')
    failed=$(grep -a "^test result:" "$out" | grep -oE '[0-9]+ failed' | grep -oE '^[0-9]+' | awk '{s+=$1} END {print s+0}')
    local resulted
    resulted=$(grep -ac "^test result:" "$out")
    if [ "$rc" -ne 0 ] && [ "$resulted" -eq 0 ]; then
        echo "group $gid: $pkg/$target CRASHED or was killed (rc=$rc, no test result line)"
        record "$gid" 0 1 0 "$(elapsed "$start" "$end")" "crash:$pkg/$target rc=$rc" ""
        return
    fi
    # not run = expected names never seen
    notrun=0
    notrunnames=""
    while IFS= read -r n; do
        if ! grep -qxF "$n" "$seen"; then
            notrun=$((notrun + 1))
            notrunnames="$notrunnames $n"
        fi
    done < "$expfile"
    if [ "$rc" -ne 0 ] && [ "$failed" -eq 0 ]; then
        # nonzero exit without a counted failure: treat as a crashed program
        failed=1
        failednames="$failednames crash:$pkg/$target-rc$rc"
    fi
    record "$gid" "$passed" "$failed" "$notrun" "$(elapsed "$start" "$end")" \
        "$(echo $failednames)" "$(echo $notrunnames)"
    echo "--- $pkg/$target: passed=$passed failed=$failed notrun=$notrun ($(elapsed "$start" "$end")s) rc=$rc ---"
}

while IFS=$'\t' read -r tag gid pkg target mode; do
    [ "$tag" = RUN ] || continue
    run_one_program "$gid" "$pkg" "$target" "$mode"
done < "$tmp/plan.txt"

# ---------------------------------------------------------------- real-data tests
while IFS=$'\t' read -r tag gid pkg target name vars; do
    [ "$tag" = REALTEST ] || continue
    exe=$(find_exe "$pkg" "$target")
    pkgdir=$(pkg_dir_of "$pkg" "$target")
    [ -n "$pkgdir" ] || pkgdir="."
    if [ -z "$exe" ]; then
        echo "real test $name: not run (no executable)"
        record "$gid" 0 1 0 0 "no-executable:$pkg/$target" ""
        continue
    fi
    # fast path: a required variable is unset -> NOT RUN without running
    unset_var=""
    for v in ${vars//,/ }; do
        eval "val=\${$v:-}"
        if [ -z "$val" ]; then unset_var=$v; fi
    done
    out="$tmp/real-$gid.log"
    start=$(now)
    if [ -n "$unset_var" ]; then
        echo "real test $name: NOT RUN ($unset_var is not set)"
        record "$gid" 0 0 1 0 "" "$name ($unset_var not set)"
        continue
    fi
    (cd "$repo/$pkgdir" && "$exe" --skip discovery --exact "$name" --ignored --nocapture \
        --test-threads=1 </dev/null >"$out" 2>&1)
    rc=$?
    end=$(now)
    result_line=$(grep -a "^test result:" "$out" | tail -1)
    classification=$("$PY" "$PLAN" classify --out "$out" --rc "$rc" --result "$result_line")
    status=$(printf '%s' "$classification" | cut -f1)
    detail=$(printf '%s' "$classification" | cut -f2-)
    case "$status" in
        passed)  record "$gid" 1 0 0 "$(elapsed "$start" "$end")" "" ""
                 echo "real test $name: passed ($(elapsed "$start" "$end")s)" ;;
        failed)  record "$gid" 0 1 0 "$(elapsed "$start" "$end")" "$name" ""
                 echo "real test $name: FAILED ($detail)" ;;
        not_run) record "$gid" 0 0 1 "$(elapsed "$start" "$end")" "" "$name ($detail)"
                 echo "real test $name: NOT RUN ($detail)" ;;
    esac
done < "$tmp/plan.txt"

# ---------------------------------------------------------------- summary
t1=$(now)
echo
echo "=== summary ==="
total_p=0 total_f=0 total_n=0 total_s=0
any_bad=0
while IFS=$'\t' read -r tag gid name expected estimated reason; do
    [ "$tag" = GROUP ] || continue
    p=0 f=0 n=0 s=0 fnames="" nnames=""
    while IFS=$'\t' read -r rg rp rf rn rs rfn rnn; do
        [ "$rg" = "$gid" ] || continue
        p=$((p + rp)); f=$((f + rf)); n=$((n + rn))
        s=$(awk -v a="$s" -v b="$rs" 'BEGIN {printf "%.1f", a + b}')
        [ -n "$rfn" ] && [ "$rfn" != "-" ] && fnames="$fnames $rfn"
        [ -n "$rnn" ] && [ "$rnn" != "-" ] && nnames="$nnames $rnn"
    done < "$tmp/rectable.txt"
    total_p=$((total_p + p)); total_f=$((total_f + f)); total_n=$((total_n + n))
    total_s=$(awk -v a="$total_s" -v b="$s" 'BEGIN {printf "%.1f", a + b}')
    echo "GROUP $name: passed $p, failed $f, not run $n, ${s}s"
    [ -n "${fnames# }" ] && echo "  FAILED:$fnames"
    [ -n "${nnames# }" ] && echo "  NOT RUN:$nnames"
    if [ "$f" -gt 0 ] || [ "$n" -gt 0 ]; then any_bad=1; fi
done < "$tmp/plan.txt"
# groups that never got a result line (e.g. all their programs failed to build)
while IFS=$'\t' read -r tag gid name expected estimated reason; do
    [ "$tag" = GROUP ] || continue
    if ! awk -F'\t' -v g="$gid" '$1==g {found=1} END {exit !found}' "$tmp/rectable.txt"; then
        echo "GROUP $name: passed 0, failed 1, not run 0, 0.0s"
        echo "  FAILED: no result (build failed or program missing)"
        any_bad=1
        total_f=$((total_f + 1))
    fi
done < "$tmp/plan.txt"

if [ -s "$tmp/build-failed.txt" ]; then any_bad=1; fi
echo "TOTAL: passed $total_p, failed $total_f, not run $total_n, ${total_s}s wall, $(elapsed "$t0" "$t1")s since start"
if [ "$any_bad" -eq 0 ]; then
    echo "RESULT: ok"
    exit 0
else
    echo "RESULT: FAILED"
    exit 1
fi
