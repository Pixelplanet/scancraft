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
if [ -n "$(git -C "$repo" status --porcelain --untracked-files=no)" ]; then
    echo "warning: the working tree has uncommitted changes; the release names commit $commit," \
         "but the binaries also contain them (SCANCRAFT_GIT_DIRTY)" >&2
fi

step "windows build" "$here/build_windows.sh"
step "linux tarball" "$here/build_linux_tarball.sh"

version="$(sed -n 's/^version *= *"\([^"]*\)".*/\1/p' "$repo/Cargo.toml" | head -1)"
zip="$OUT/scancraft-$version-windows-x64.zip"
setup="$OUT/ScanCraft-Setup-$version.exe"
tarball="$OUT/scancraft-$version-linux-x64.tar.gz"
for f in "$zip" "$setup" "$tarball"; do
    [ -f "$f" ] || { echo "missing $f; the release needs all three files" >&2; exit 1; }
done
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
    # A release can only point at a commit GitHub knows (it answered 422 otherwise).
    slug="$(gh repo view --json nameWithOwner --jq .nameWithOwner)"
    gh api "repos/$slug/commits/$commit" >/dev/null 2>&1 || {
        echo "commit $commit is not on GitHub: push the branch first" >&2; exit 1; }
    step "release (draft)" gh release create "$TAG" --draft --target "$commit" --title "$TAG" \
        --notes-file "$notes" "$zip" "$setup" "$tarball" "$OUT/SHA256SUMS"
    url="$(gh release view "$TAG" --json url --jq .url)"
    echo "draft release: $url"
fi
echo "timings: $timings (per-step details in $OUT/timings.txt)"
cat "$timings"
echo "-- $OUT/timings.txt (from the build scripts)"
cat "$OUT/timings.txt" 2>/dev/null || true
