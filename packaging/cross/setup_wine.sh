#!/usr/bin/env bash
# Installs WineHQ's Wine (stable, pinned version) into $WINE_ROOT without root, for
# build_windows.sh and test_installer_wine.sh. Also creates the Wine prefix once, because the
# first start of a new prefix (wineboot) takes minutes; later starts reuse it.
#
#   packaging/cross/setup_wine.sh
#   WINE_ROOT=/data/wine packaging/cross/setup_wine.sh     # other place
#
# Why not the distribution's Wine: Debian's wine64 cannot run 32-bit programs, and ISCC.exe
# (Inno Setup's compiler, always a 32-bit x86 program) needs that. WineHQ's amd64 package ships
# the WoW64 loader (wine 9+ "new WoW64"), but the 32-bit Windows DLLs it loads live in the
# separate i386 package. Installing that package with apt needs the i386 architecture, which
# collides with the DHI-pinned libgcc-s1 on the agent-pool image ("libgcc-s1:i386 breaks
# libgcc-s1 (!= 14.2.0-19)"). Its files do not depend on 32-bit Unix libraries in WoW64 mode,
# so this script unpacks the three .deb files side by side instead of installing them.
#
# The packages are pinned by version and SHA-256 (from the repository's Packages index of
# 2026-12-03); a changed download is refused. To use a system WineHQ installation instead, see
# README.md ("Wine").
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CACHE="${CACHE:-$HOME/.cache/scancraft-windows}"
WINE_ROOT="${WINE_ROOT:-$CACHE/winehq}"
WINE_VERSION="${WINE_VERSION:-11.0.0.0~trixie-1}"
WINE_SUITE="${WINE_SUITE:-trixie}"
BASE="${WINE_BASE_URL:-https://dl.winehq.org/wine-builds/debian}"
# The WineHQ archive signing key, for systems that install through apt instead (README.md).
WINEHQ_KEY_FINGERPRINT="D43F 6401 4536 9C51 D786  DDEA 76F1 A20F F987 672F"

# package|architecture|sha256
DEBS=(
  "wine-stable|amd64|b44710c2a6ff960e218a7fac7503860e04db0ef838996ea856336efb505f9898"
  "wine-stable-amd64|amd64|5e12c8ed66d3e070fdfe20cd671e8fee7dbb16c40803d607052350c78b9ab589"
  "wine-stable-i386|i386|e35945ec82884b1f420bcf6e7e60410d3c826375464f559b76dc47b27fcf8da6"
)

need() { command -v "$1" >/dev/null 2>&1 || { echo "missing tool: $1 ($2)" >&2; exit 1; }; }
need curl "download the WineHQ packages"
need dpkg-deb "unpack a .deb (dpkg)"
need sha256sum "verify the download"

mkdir -p "$CACHE"
if [ -x "$WINE_ROOT/bin/wine" ] && "$WINE_ROOT/bin/wine" --version >/dev/null 2>&1; then
    echo "wine already at $WINE_ROOT: $("$WINE_ROOT/bin/wine" --version)"
else
    tmp="$CACHE/wine-download"
    rm -rf "$tmp"; mkdir -p "$tmp"
    for row in "${DEBS[@]}"; do
        IFS='|' read -r pkg arch sha <<<"$row"
        file="${pkg}_${WINE_VERSION}_${arch}.deb"
        url="$BASE/pool/main/w/wine/$file"
        echo "fetch $file"
        curl -sSfL --retry 3 -o "$tmp/$file" "$url"
        echo "$sha  $tmp/$file" | sha256sum -c --quiet - || {
            echo "SHA-256 mismatch for $file (expected $sha); refusing to install" >&2
            exit 1
        }
    done
    rm -rf "$WINE_ROOT"; mkdir -p "$WINE_ROOT"
    for row in "${DEBS[@]}"; do
        IFS='|' read -r pkg arch sha <<<"$row"
        dpkg-deb -x "$tmp/${pkg}_${WINE_VERSION}_${arch}.deb" "$tmp/root"
    done
    # All three unpack to opt/wine-stable/: the loader and data, the 64-bit side, the 32-bit
    # Windows DLLs. i386-unix needs 32-bit Unix libraries and is not used by WoW64.
    cp -a "$tmp/root/opt/wine-stable/." "$WINE_ROOT/"
    rm -rf "$WINE_ROOT/lib/wine/i386-unix" "$tmp"
    "$WINE_ROOT/bin/wine" --version
fi

# One prefix only, reused by every build: creating one costs minutes here. wineboot returns
# before its background job has finished installing wine.inf, so wait for the 32-bit Windows
# DLLs it unpacks (syswow64); a prefix without them cannot run ISCC.exe.
prefix="${WINEPREFIX:-$WINE_ROOT/prefix}"
if [ ! -f "$prefix/drive_c/windows/syswow64/kernel32.dll" ]; then
    echo "creating the Wine prefix $prefix (one to three minutes)"
    WINEPREFIX="$prefix" WINEDLLOVERRIDES='mscoree,mshtml=' WINEDEBUG=-all \
        "$WINE_ROOT/bin/wineboot" -i >/dev/null 2>&1 || true
    for _ in $(seq 1 180); do
        [ -f "$prefix/drive_c/windows/syswow64/kernel32.dll" ] && break
        sleep 1
    done
    [ -f "$prefix/drive_c/windows/syswow64/kernel32.dll" ] || {
        echo "wineboot did not finish the prefix $prefix (see README.md, Wine)" >&2; exit 1; }
    # Let the remaining background setup (services, font links) settle before the first build.
    WINEPREFIX="$prefix" WINEDEBUG=-all "$WINE_ROOT/bin/wineserver" -w 2>/dev/null || sleep 5
fi
echo "wine: $("$WINE_ROOT/bin/wine" --version), prefix: $prefix"
echo "set CACHE=$CACHE (or WINE=$WINE_ROOT/bin/wine WINEPREFIX=$prefix) when calling build_windows.sh"
