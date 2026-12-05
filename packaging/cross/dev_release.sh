#!/usr/bin/env bash
# One command for a dev build from the agent pool: the Windows zip and installer
# (build_windows.sh), the Linux tar.gz (build_linux_tarball.sh), one SHA256SUMS over the three,
# and a DRAFT GitHub release named build-<short sha>. It never publishes and refuses a tag that
# starts with v (those publish releases through .github/workflows/windows.yml).
#
#   SCANCRAFT_ACCEPT_MSVC_LICENSE=1 packaging/cross/dev_release.sh
#   DRY_RUN=1 packaging/cross/dev_release.sh        # build and summarise, create no release
#   TAG=build-foo packaging/cross/dev_release.sh    # other tag
#
# Needs an authenticated `gh` for the release step. Environment of the two build scripts (OUT,
# TARGET_DIR, CACHE, TARGET=gnu|msvc, SKIP_*) passes through.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
OUT="${OUT:-$HOME/dist-windows}"
mkdir -p "$OUT"
# The two build scripts write $OUT/timings.txt; this script keeps its own steps beside it.
timings="$OUT/dev-timings.txt"
: > "$timings"

step() { # step <name> <command...>
    local name="$1"; shift
    local t0 t1
    echo "== $name"
    t0=$(date +%s)
    "$@"
    t1=$(date +%s)
    printf '%-28s %5d s\n' "$name" "$((t1 - t0))" | tee -a "$timings"
}

commit="$(git -C "$repo" rev-parse HEAD)"
short="$(git -C "$repo" rev-parse --short=7 HEAD)"
TAG="${TAG:-build-$short}"
case "$TAG" in
    v*) echo "refusing tag '$TAG': tags starting with v publish releases from the workflow" >&2; exit 2;;
esac
# The release must be built from source here: a skipped build would publish another commit's
# binaries under this commit's name.
if [ -n "${SKIP_BUILD:-}" ] || [ -n "${SKIP_INSTALLER:-}" ]; then
    echo "dev_release.sh does not take SKIP_BUILD/SKIP_INSTALLER: the release must build everything" >&2
    exit 2
fi
if [ -n "$(git -C "$repo" status --porcelain --untracked-files=no)" ]; then
    echo "warning: the working tree has uncommitted changes; the release names commit $commit," \
         "but the binaries also contain them (SCANCRAFT_GIT_DIRTY)" >&2
fi

# Check the release name and the commit before spending minutes on the build. Drafts have no
# git tag, so `git ls-remote` alone would miss a previous draft of the same name: ask GitHub.
SLUG=""
preflight() {
    local out tags
    SLUG="$(gh repo view --json nameWithOwner --jq .nameWithOwner 2>&1)" || {
        echo "cannot ask GitHub for the repository: $SLUG" >&2; exit 1; }
    if out="$(gh release view "$TAG" --json tagName 2>&1)"; then
        echo "a release named '$TAG' already exists (a draft counts); delete it first:" >&2
        echo "  gh release delete '$TAG' --yes   # only if it is a draft" >&2
        exit 1
    fi
    case "$out" in
        *"release not found"*) ;;
        *) echo "cannot check whether release '$TAG' exists: $out" >&2; exit 1;;
    esac
    tags="$(git -C "$repo" ls-remote --tags origin "$TAG")" || {
        echo "cannot read tags from origin" >&2; exit 1; }
    [ -z "$tags" ] || { echo "tag '$TAG' already exists on origin" >&2; exit 1; }
    if ! out="$(gh api "repos/$SLUG/commits/$commit" 2>&1)"; then
        case "$out" in
            *"HTTP 404"*|*"Not Found"*)
                echo "commit $commit is not on GitHub: push the branch first" >&2; exit 1;;
            *) echo "cannot check that GitHub has commit $commit: $out" >&2; exit 1;;
        esac
    fi
}
[ "${DRY_RUN:-}" = 1 ] || preflight

version="$(sed -n 's/^version *= *"\([^"]*\)".*/\1/p' "$repo/Cargo.toml" | head -1)"
zip="$OUT/scancraft-$version-windows-x64.zip"
setup="$OUT/ScanCraft-Setup-$version.exe"
tarball="$OUT/scancraft-$version-linux-x64.tar.gz"
# Start clean: a step that fails or is skipped must not leave an older file behind to be
# published under this commit's name and checksum.
rm -f "$zip" "$setup" "$tarball" "$OUT/SHA256SUMS" "$OUT/pe-checks.txt"

# The Linux tarball needs nothing from the Windows build, and a cold Windows build spends its first
# 6-8 minutes downloading the Windows SDK/CRT (network-bound, the CPUs idle), so the native Linux
# build runs beside it (docs/reports/2026-12-04-cross-build-wine.md). Both cargo runs share
# $TARGET_DIR; when the SDK is cached cargo's own build-directory lock makes the second wait, so a
# warm run takes as long as before. Its output goes to $OUT/linux-build.log and is printed after.
linux_log="$OUT/linux-build.log"
linux_pid=
# The background job gets its own process group (job control on for the `&`), so that one signal
# to the group reaches the subshell, build_linux_tarball.sh, cargo and every rustc. Without it a
# failed Windows build would leave cargo running (holding the target-dir lock, and finishing a
# stale tarball into $OUT after this script has ended).
stop_linux() {
    [ -n "$linux_pid" ] || return 0
    kill -TERM -- "-$linux_pid" 2>/dev/null || true
    for _ in 1 2 3 4 5 6 7 8 9 10; do
        kill -0 -- "-$linux_pid" 2>/dev/null || break
        sleep 1
    done
    kill -KILL -- "-$linux_pid" 2>/dev/null || true
    wait "$linux_pid" 2>/dev/null || true
    linux_pid=
}
# set -m gives the job its own process group; its stdin is then no longer /dev/null by default (a
# terminal would stop it with SIGTTIN and `wait` would hang), hence </dev/null. Limit: a SIGKILL of
# this script no longer reaches the group (TERM, INT and a normal exit still do, through the trap).
set -m
(step "linux tarball" "$here/build_linux_tarball.sh") > "$linux_log" 2>&1 </dev/null &
linux_pid=$!
set +m
trap stop_linux EXIT
step "windows build" "$here/build_windows.sh"
echo "== waiting for the linux tarball (started beside the windows build)"
linux_status=0
wait "$linux_pid" || linux_status=$?
linux_pid=
trap - EXIT
if [ "$linux_status" != 0 ]; then
    echo "linux tarball build failed; its output:" >&2
    cat "$linux_log" >&2
    exit 1
fi
echo "-- linux tarball build output ($linux_log)"
cat "$linux_log"

for f in "$zip" "$setup" "$tarball"; do
    [ -f "$f" ] || { echo "missing $f; the release needs all three files" >&2; exit 1; }
done
# build_windows.sh fails on a bad PE check, but do not rely on one script for that.
if grep -q "WARNING" "$OUT/pe-checks.txt" 2>/dev/null; then
    echo "PE checks found problems (see $OUT/pe-checks.txt); not creating a release" >&2
    exit 1
fi
(cd "$OUT" && sha256sum "$(basename "$zip")" "$(basename "$setup")" "$(basename "$tarball")" > SHA256SUMS)

info="$OUT/build-info.txt"
target="$(sed -n 's/^target: //p' "$info" 2>/dev/null | head -1)"
target="${target:-unknown}"
inno="$(sed -n 's/^inno: //p' "$info" 2>/dev/null | head -1)"
wine="$(sed -n 's/^wine: //p' "$info" 2>/dev/null | head -1)"
notes="$OUT/release-notes.md"
{
    printf 'Dev build from the agent pool (not code-signed, not a release).\n\n'
    printf -- '- commit: `%s`\n' "$commit"
    printf -- '- Windows target: `%s` (static C runtime)\n' "$target"
    printf -- '- installer: Inno Setup %s under %s\n' "${inno:-6}" "${wine:-Wine}"
    printf -- '- files: `%s`, `%s`, `%s`, `SHA256SUMS`\n' \
        "$(basename "$zip")" "$(basename "$setup")" "$(basename "$tarball")"
    printf '\nBuilt by packaging/cross/dev_release.sh on Linux. Draft: nothing is published.\n'
} > "$notes"
cat "$notes"

if [ "${DRY_RUN:-}" = 1 ]; then
    echo "DRY_RUN=1: not creating release $TAG"
else
    # preflight() ran before the build: the name is free and GitHub has the commit.
    step "release (draft)" gh release create "$TAG" --draft --target "$commit" --title "$TAG" \
        --notes-file "$notes" "$zip" "$setup" "$tarball" "$OUT/SHA256SUMS"
    url="$(gh release view "$TAG" --json url --jq .url)"
    echo "draft release: $url"
fi
echo "timings: $timings (per-step details in $OUT/timings.txt)"
cat "$timings"
echo "-- $OUT/timings.txt (from the build scripts)"
cat "$OUT/timings.txt" 2>/dev/null || true
