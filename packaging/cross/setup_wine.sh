#!/usr/bin/env bash
# Installs WineHQ's Wine (stable, pinned version) for build_windows.sh and test_installer_wine.sh,
# and creates the Wine prefix once (the first start of a new prefix takes minutes; later starts
# reuse it).
#
#   packaging/cross/setup_wine.sh              # unpack the pinned packages into $CACHE/winehq
#   WINE_VIA_APT=1 packaging/cross/setup_wine.sh   # install through apt instead (needs root)
#
# Why not the distribution's Wine: Debian's wine64 cannot run 32-bit programs, and ISCC.exe
# (Inno Setup's compiler, always a 32-bit x86 program) needs that. WineHQ's amd64 package ships
# the WoW64 loader (wine 9+ "new WoW64"), but the 32-bit Windows DLLs it loads live in the
# separate i386 package. Installing that package with apt needs the i386 architecture, which
# collides with the DHI-pinned libgcc-s1 on the agent-pool image ("libgcc-s1:i386 breaks
# libgcc-s1 (!= 14.2.0-19)"); the downgrade apt proposes removes gcc and clang. In WoW64 mode
# those DLLs are pure PE files and need no 32-bit Unix libraries, so the default path unpacks the
# three .deb files side by side instead of installing them.
#
# The packages are pinned by version and SHA-256 (from the repository's Packages index of
# 2026-12-03); a changed download is refused. The apt path verifies the archive key's
# fingerprint first.
set -euo pipefail

CACHE="${CACHE:-$HOME/.cache/scancraft-windows}"
WINE_ROOT="${WINE_ROOT:-$CACHE/winehq}"
# One prefix for every build script. It does not depend on where Wine lives: build_windows.sh
# and test_installer_wine.sh default to the same path, also after WINE_VIA_APT=1 (where the Wine
# tree is $CACHE/wine-system instead).
PREFIX="${WINEPREFIX:-$CACHE/winehq/prefix}"
# Without trailing slashes (never '/' to empty), for the messages. The re-unpack below does not
# rely on the spelling: it compares canonical paths (realpath -m) to keep the prefix.
strip_slashes() { local p="$1"; while [ "${p%/}" != "$p" ] && [ -n "${p%/}" ]; do p="${p%/}"; done; printf '%s' "$p"; }
PREFIX="$(strip_slashes "$PREFIX")"
WINE_ROOT="$(strip_slashes "$WINE_ROOT")"
WINE_VERSION="${WINE_VERSION:-11.0.0.0~trixie-1}"
WINE_SUITE="${WINE_SUITE:-trixie}"
BASE="${WINE_BASE_URL:-https://dl.winehq.org/wine-builds/debian}"
# WineHQ's archive signing key (https://dl.winehq.org/wine-builds/winehq.key).
WINEHQ_KEY_FINGERPRINT="D43F640145369C51D786DDEA76F1A20FF987672F"

# package|architecture|sha256 of wine 11.0.0.0~trixie-1
DEBS=(
  "wine-stable|amd64|b44710c2a6ff960e218a7fac7503860e04db0ef838996ea856336efb505f9898"
  "wine-stable-amd64|amd64|5e12c8ed66d3e070fdfe20cd671e8fee7dbb16c40803d607052350c78b9ab589"
  "wine-stable-i386|i386|e35945ec82884b1f420bcf6e7e60410d3c826375464f559b76dc47b27fcf8da6"
)

. "$(dirname "${BASH_SOURCE[0]}")/wine_guard.sh"
# Fail before the 228 MB download if Wine could not start anyway (libfontconfig, see wine_guard.sh).
wine_check_host_libs || exit 1

need() { command -v "$1" >/dev/null 2>&1 || { echo "missing tool: $1 ($2)" >&2; exit 1; }; }

install_via_apt() { # the repository way: needs root and a working i386 multiarch
    need curl "download the WineHQ key"
    need gpg "check the WineHQ key fingerprint"
    local key fp count
    key="$(mktemp)"
    curl -sSfL --retry 3 -o "$key" "https://dl.winehq.org/wine-builds/winehq.key"
    # Only the primary keys' fingerprints: subkey fpr records are not separate keys. Exactly one
    # primary key must be in the file, or the whole file must not be dearmored into the keyring.
    fp="$(gpg --show-keys --with-colons "$key" 2>/dev/null | awk -F: '
        /^pub:/ { primary = 1; next }
        /^fpr:/ && primary { print $10; primary = 0 }')"
    count="$(printf '%s\n' "$fp" | grep -c . || true)"
    if [ "$count" != 1 ] || [ "$fp" != "$WINEHQ_KEY_FINGERPRINT" ]; then
        echo "WineHQ key has primary fingerprints '$fp' (need exactly one, $WINEHQ_KEY_FINGERPRINT); refusing" >&2
        rm -f "$key"; exit 1
    fi
    echo "WineHQ key fingerprint ok ($fp)"
    sudo gpg --dearmor --yes -o /etc/apt/keyrings/winehq-archive.gpg "$key"
    rm -f "$key"
    echo "deb [signed-by=/etc/apt/keyrings/winehq-archive.gpg] $BASE/ $WINE_SUITE main" \
        | sudo tee /etc/apt/sources.list.d/winehq.list >/dev/null
    sudo dpkg --add-architecture i386
    sudo apt-get update -qq
    sudo apt-get install -y --no-install-recommends "winehq-stable=$WINE_VERSION"
    WINE_BIN="$(command -v wine)"
    # The system Wine's own files stay in /opt/wine-stable; the prefix is $PREFIX, unchanged.
    WINE_ROOT="$CACHE/wine-system"
}

WINE_BIN=""
if [ "${WINE_VIA_APT:-}" = 1 ]; then
    install_via_apt
fi
if [ -z "$WINE_BIN" ]; then
    need curl "download the WineHQ packages"
    need dpkg-deb "unpack a .deb (dpkg)"
    need sha256sum "verify the download"
    need realpath "compare paths before replacing an old Wine (coreutils)"
    mkdir -p "$CACHE"
    if [ -x "$WINE_ROOT/bin/wine" ] && "$WINE_ROOT/bin/wine" --version >/dev/null 2>&1; then
        echo "wine already at $WINE_ROOT: $("$WINE_ROOT/bin/wine" --version)"
    else
        tmp="$CACHE/wine-download"
        rm -rf "$tmp"; mkdir -p "$tmp"
        for row in "${DEBS[@]}"; do
            IFS='|' read -r pkg arch sha <<<"$row"
            file="${pkg}_${WINE_VERSION}_${arch}.deb"
            echo "fetch $file"
            curl -sSfL --retry 3 -o "$tmp/$file" "$BASE/pool/main/w/wine/$file"
            echo "$sha  $tmp/$file" | sha256sum -c --quiet - || {
                echo "SHA-256 mismatch for $file (expected $sha); refusing to install" >&2
                exit 1
            }
        done
        # Replace an older unpacked Wine, but never the prefix (it lives inside $WINE_ROOT by
        # default and takes minutes to make; this branch also triggers when only `wine --version`
        # failed). Both sides are canonical paths (realpath -m: '//', '/./', '..', symlinks and a
        # relative spelling all resolve the same), compared as literal strings (find -path would
        # read glob characters in the path as a pattern); an entry that is the prefix or contains
        # it further down is kept. A failing realpath stops the script (errexit), never deletes.
        mkdir -p "$WINE_ROOT"
        (
            shopt -s dotglob nullglob
            keep="$(realpath -m -- "$PREFIX")"
            for entry in "$WINE_ROOT"/*; do
                canon="$(realpath -m -- "$entry")"
                case "$keep/" in "$canon"/*) continue;; esac
                rm -rf "$entry"
            done
        )
        for row in "${DEBS[@]}"; do
            IFS='|' read -r pkg arch sha <<<"$row"
            dpkg-deb -x "$tmp/${pkg}_${WINE_VERSION}_${arch}.deb" "$tmp/root"
        done
        # All three unpack to opt/wine-stable/: the loader and its data, the 64-bit side, the
        # 32-bit Windows DLLs. i386-unix needs 32-bit Unix libraries; WoW64 does not use it.
        cp -a "$tmp/root/opt/wine-stable/." "$WINE_ROOT/"
        rm -rf "$WINE_ROOT/lib/wine/i386-unix" "$tmp"
        "$WINE_ROOT/bin/wine" --version
    fi
    WINE_BIN="$WINE_ROOT/bin/wine"
fi

# One prefix only, reused by every build ($PREFIX, the same default build_windows.sh uses).
# wineboot returns before its background job has installed wine.inf, so wait for the 32-bit
# Windows DLLs it unpacks (syswow64); a prefix without them cannot run ISCC.exe.
#
# Every Wine start here is bounded (wine_guard.sh): a time limit, and a watchdog that stops Wine
# when explorer.exe processes pile up or memory runs low. Without it a Wine that cannot start
# its graphics layer (libfontconfig missing) used to fill the whole machine, see
# docs/reports/2026-12-04-cross-build-wine.md. No display is needed for the prefix.
prefix="$PREFIX"
WINE_DIR="${WINE_BIN%/*}"
export WINEPREFIX="$prefix"   # the guard stops only the Wine processes of this prefix
if [ ! -f "$prefix/drive_c/windows/syswow64/kernel32.dll" ] || [ ! -f "$prefix/system.reg" ]; then
    echo "creating the Wine prefix $prefix (about 10 s, at most ${WINE_PREFIX_TIMEOUT:-240} s)"
    t0=$(date +%s)
    # wineboot and the wait for its background job are ONE guarded command: the watchdog watches
    # the Wine processes until the 32-bit DLLs are there (exit 3: wineboot failed, 4: no DLLs).
    rc=0
    wine_guarded "${WINE_PREFIX_TIMEOUT:-240}" bash -c '
        WINEDLLOVERRIDES="mscoree,mshtml=" WINEDEBUG=-all "$1" -i >/dev/null 2>&1 || exit 3
        for _ in $(seq 1 "$3"); do [ -f "$2" ] && exit 0; sleep 1; done
        exit 4' _ "$WINE_DIR/wineboot" "$prefix/drive_c/windows/syswow64/kernel32.dll" 60 || rc=$?
    case "$rc" in
        0) ;;
        3) wine_kill_all   # the half-made prefix's wineserver and services
           echo "wineboot failed to create the prefix $prefix (see README.md, Wine)" >&2; exit 1;;
        4) wine_kill_all
           echo "wineboot did not finish the prefix $prefix (no syswow64/kernel32.dll after 60 s; see README.md, Wine)" >&2
           exit 1;;
        *) echo "creating the prefix $prefix failed (status $rc; see README.md, Wine)" >&2; exit 1;;
    esac
    # Let the remaining background setup (services, font links) settle before the first build:
    # wineserver -w returns when the last Wine process of the prefix has ended.
    wine_guarded "${WINE_SETTLE_TIMEOUT:-90}" env WINEDEBUG=-all "$WINE_DIR/wineserver" -w || {
        echo "wineserver did not settle within ${WINE_SETTLE_TIMEOUT:-90} s after the prefix was made; Wine stopped" >&2
        exit 1; }
    echo "prefix created in $(( $(date +%s) - t0 )) s"
fi
echo "wine: $("$WINE_BIN" --version), prefix: $prefix"
echo "set CACHE=$CACHE (or WINE=$WINE_BIN WINEPREFIX=$prefix) when calling build_windows.sh"
