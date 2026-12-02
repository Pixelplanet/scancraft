#!/usr/bin/env bash
# Builds the ScanCraft Windows release on Linux: scancraft.exe and the tools that
# packaging/windows/build_release.ps1 ships, the portable zip (same layout), and the Inno Setup
# installer compiled by ISCC.exe under Wine. Same outputs as the GitHub workflow, minus the
# unit-test run (run `cargo test --release --workspace` separately).
#
#   packaging/cross/build_windows.sh                 # everything, output in ~/dist-windows
#   OUT=/data/dist packaging/cross/build_windows.sh  # other output folder
#   SKIP_BUILD=1 packaging/cross/build_windows.sh    # package the binaries already built
#   ISCC=/path/to/ISCC.exe packaging/cross/build_windows.sh   # use your own Inno Setup 6
#   SKIP_INSTALLER=1 packaging/cross/build_windows.sh        # zip only
#
# Steps are timed (see $OUT/timings.txt). Read packaging/cross/README.md first: prerequisites,
# what each step needs, cache tips.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
OUT="${OUT:-$HOME/dist-windows}"
TARGET_DIR="${TARGET_DIR:-$HOME/target}"
CACHE="${CACHE:-$HOME/.cache/scancraft-windows}"
TRIPLE=x86_64-pc-windows-gnu
INNO_NPM_VERSION="${INNO_NPM_VERSION:-6.4.1}"
# Docker image with a working 32-bit Wine (Wine 11, Debian based), pinned by digest.
WINE_IMAGE="${WINE_IMAGE:-scottyhardy/docker-wine@sha256:c61cfc490aaee10b96782b88733a0f3d0e7b425d93b4e96617d9ab9a2b6bcfd2}"
# npm package "innosetup" (6.4.1) bundles Inno Setup's own ISCC.exe; its tarball integrity is
# checked below against the registry's sha512.
mkdir -p "$OUT" "$CACHE"
timings="$OUT/timings.txt"
: > "$timings"

step() { # step <name> <command...>: runs it and records the wall time
    local name="$1"; shift
    local t0 t1
    echo "== $name"
    t0=$(date +%s)
    "$@"
    t1=$(date +%s)
    printf '%-28s %5d s\n' "$name" "$((t1 - t0))" | tee -a "$timings"
}

need() { command -v "$1" >/dev/null 2>&1 || { echo "missing tool: $1 ($2)" >&2; exit 1; }; }

prereqs() {
    . "$HOME/.cargo/env" 2>/dev/null || true
    need cargo "Rust, see .agent-pool/setup.sh"
    need python3 "for the npm/zip helpers"
    need x86_64-w64-mingw32-gcc "apt: mingw-w64"
    need x86_64-w64-mingw32-windres "apt: binutils-mingw-w64"
    rustup target add "$TRIPLE" >/dev/null
    if [ -z "${SKIP_INSTALLER:-}" ] && [ "${WINE_MODE:-auto}" = native ]; then need wine "apt: wine (for ISCC.exe)"; fi
}

# Inno Setup 6 compiler: $ISCC if set, else the npm package's ISCC.exe (cached).
fetch_iscc() {
    if [ -n "${ISCC:-}" ]; then echo "ISCC=$ISCC"; return; fi
    local dir="$CACHE/innosetup-$INNO_NPM_VERSION"
    if [ ! -f "$dir/package/bin/ISCC.exe" ]; then
        local meta tgz tmp
        meta="$(mktemp)"; tgz="$(mktemp)"
        curl -sSfL "https://registry.npmjs.org/innosetup/$INNO_NPM_VERSION" -o "$meta"
        python3 -I - "$meta" > "$tgz.url" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
print(d["dist"]["tarball"], d["dist"]["integrity"], sep="\n")
PY
        local url integ
        url="$(sed -n 1p "$tgz.url")"; integ="$(sed -n 2p "$tgz.url")"
        curl -sSfL "$url" -o "$tgz"
        python3 -I - "$tgz" "$integ" <<'PY'
import base64, hashlib, sys
algo, _, b64 = sys.argv[2].partition("-")
digest = base64.b64encode(hashlib.new(algo, open(sys.argv[1], "rb").read()).digest()).decode()
if digest != b64:
    sys.exit("innosetup tarball integrity mismatch")
print("innosetup tarball integrity ok (" + algo + ")")
PY
        rm -rf "$dir"; mkdir -p "$dir"
        tar xzf "$tgz" -C "$dir"
        rm -f "$meta" "$tgz" "$tgz.url"
    fi
    ISCC="$dir/package/bin/ISCC.exe"
    echo "ISCC=$ISCC (npm innosetup $INNO_NPM_VERSION)"
}

build() {
    export CARGO_TARGET_DIR="$TARGET_DIR"
    export CARGO_INCREMENTAL=0
    export CARGO_TARGET_X86_64_PC_WINDOWS_GNU_LINKER=x86_64-w64-mingw32-gcc
    # Static C runtime and libgcc/libstdc++ like the MSVC build's static CRT: runs without redists.
    export RUSTFLAGS="-C target-feature=+crt-static"
    cd "$repo"
    cargo build --release --target "$TRIPLE" -p scancraft -j"$(nproc)"
    # The tools build_release.ps1 ships (its $tools list).
    cargo build --release --target "$TRIPLE" -p scancraft-driver-revopoint -j"$(nproc)" \
        --example mode_check --example live_scan --example stream_probe
    cargo build --release --target "$TRIPLE" -p scancraft-align -j"$(nproc)" --example merge_ply
    if [ -f crates/scancraft-mesh/examples/solid_ply.rs ]; then
        cargo build --release --target "$TRIPLE" -p scancraft-mesh -j"$(nproc)" --example solid_ply
    fi
}

stage_zip() {
    local version date name stage rel="$TARGET_DIR/$TRIPLE/release"
    version="$(sed -n 's/^version *= *"\([^"]*\)".*/\1/p' "$repo/Cargo.toml" | head -1)"
    date="$(date +%Y-%m-%d)"
    name="scancraft-$version-windows-x64"
    stage="$OUT/$name"
    rm -rf "$stage" "$OUT/$name.zip"
    mkdir -p "$stage/tools" "$stage/icons"
    cp "$rel/scancraft.exe" "$stage/"
    for ex in mode_check live_scan stream_probe; do cp "$rel/examples/$ex.exe" "$stage/tools/"; done
    cp "$rel/examples/merge_ply.exe" "$stage/tools/"
    [ -f "$rel/examples/solid_ply.exe" ] && cp "$rel/examples/solid_ply.exe" "$stage/tools/"
    # CRLF for the batch file and text files, as the Windows script writes them.
    sed 's/\r*$/\r/' "$repo/packaging/windows/ScanCraft (record).bat" > "$stage/ScanCraft (record).bat"
    for ico in scancraft-record scancraft-mock scancraft-project scancraft-bundle; do
        cp "$repo/packaging/icons/$ico.ico" "$stage/icons/"
    done
    cp "$repo/apps/scancraft/ATTRIBUTION.md" "$stage/"
    cp "$repo/LICENSE-MIT" "$repo/LICENSE-APACHE" "$stage/"
    sed -e "s/@VERSION@/$version/g" -e "s/@DATE@/$date/g" "$repo/packaging/windows/README.txt" \
        | sed 's/\r*$/\r/' > "$stage/README.txt"
    printf '%s\n%s\n' "$version" "$date" > "$stage/VERSION.txt"
    # Same entries as Compress-Archive: the folder "$name" at the top of the zip.
    (cd "$OUT" && python3 -I -m zipfile -c "$name.zip" "$name")
    echo "$OUT/$name.zip"
}

# Runs ISCC.exe (32-bit Windows program) under Wine. Two ways:
#  - docker (default when the Docker daemon works): the Wine image $WINE_IMAGE, which ships a
#    working 32-bit Wine. Host paths are mounted at the same place inside, so the Windows path of
#    a host path is Z:\<path>, Z: being the root of the container's file system.
#  - native: a Wine on this host that can run 32-bit programs (Debian's wine64 cannot; see README).
iscc_run() { # iscc_run <args...>
    local iscc_dir
    iscc_dir="$(dirname "$ISCC")"
    if [ "${WINE_MODE:-auto}" != native ] && docker info >/dev/null 2>&1; then
        docker run --rm --entrypoint /bin/bash --user "$(id -u):$(id -g)" \
            -v "$iscc_dir:$iscc_dir:ro" -v "$OUT:$OUT" -v "$repo:$repo:ro" \
            -e WINEDEBUG=-all -e HOME=/tmp/h -e WINEPREFIX=/tmp/h/prefix \
            "$WINE_IMAGE" -c 'mkdir -p "$HOME"; wine "$@"' _ "$ISCC" "$@"
    else
        export WINEDEBUG=-all WINEPREFIX="${WINEPREFIX:-$CACHE/wineprefix}"
        wine "$ISCC" "$@"
    fi
}
winpath() { # host absolute path -> Windows path as seen by the Wine that iscc_run starts
    if [ "${WINE_MODE:-auto}" != native ] && docker info >/dev/null 2>&1; then
        printf 'Z:%s\n' "$(printf '%s' "$1" | sed 's#/#\\#g')"
    else
        winepath -w "$1"
    fi
}

installer() {
    local version name stage work license setup
    version="$(sed -n 's/^version *= *"\([^"]*\)".*/\1/p' "$repo/Cargo.toml" | head -1)"
    name="scancraft-$version-windows-x64"
    stage="$OUT/$name"
    work="$OUT/installer-work"
    setup="$OUT/ScanCraft-Setup-$version.exe"
    rm -rf "$work" "$setup"; mkdir -p "$work"
    license="$work/LICENSE.txt"
    {
        printf 'ScanCraft is licensed under the MIT licence or the Apache License 2.0, at your option. Both texts follow.\r\n\r\n'
        sed 's/\r*$/\r/' "$repo/LICENSE-MIT"
        printf '\r\n========================================================================\r\n\r\n'
        sed 's/\r*$/\r/' "$repo/LICENSE-APACHE"
    } > "$license"
    iscc_run /Q "/DAppVersion=$version" "/DStageDir=$(winpath "$stage")" "/DOutDir=$(winpath "$OUT")" \
        "/DLicenseFile=$(winpath "$license")" "$(winpath "$repo/packaging/windows/scancraft.iss")"
    rm -rf "$work"
    [ -f "$setup" ] || { echo "ISCC did not produce $setup" >&2; return 1; }
    echo "$setup"
}

checksums() {
    local version name files=()
    version="$(sed -n 's/^version *= *"\([^"]*\)".*/\1/p' "$repo/Cargo.toml" | head -1)"
    name="scancraft-$version-windows-x64"
    for f in "$name.zip" "ScanCraft-Setup-$version.exe"; do [ -f "$OUT/$f" ] && files+=("$f"); done
    (cd "$OUT" && sha256sum "${files[@]}" > SHA256SUMS && cat SHA256SUMS)
}

# Quick checks that need no Windows: PE machine/subsystem, the icon+version resource, imports.
pe_checks() {
    local exe="$1" objdump=x86_64-w64-mingw32-objdump
    "$objdump" -f "$exe" | grep -E "file format"
    "$objdump" -p "$exe" | grep -E "^Subsystem"
    echo "imports:"; "$objdump" -p "$exe" | awk '/DLL Name/{print "  " $3}' | sort -u
    if strings -el "$exe" | grep -qx "ScanCraft"; then echo "version resource: ProductName/FileDescription present"; fi
    "$objdump" -h "$exe" | grep -q "\.rsrc" && echo ".rsrc section present"
}

prereqs
if [ -z "${SKIP_BUILD:-}" ]; then step "cargo build (release)" build; fi
step "zip" stage_zip >/dev/null
# The installer is optional: without a working Wine the zip still ships (see README.md).
installer_ok=0
if [ -z "${SKIP_INSTALLER:-}" ] && fetch_iscc; then
    if step "installer (ISCC under wine)" installer >/dev/null; then installer_ok=1; fi
fi
[ "$installer_ok" = 1 ] || echo "installer NOT built (SKIP_INSTALLER or ISCC/wine failed); zip only" | tee -a "$timings"
step "checksums" checksums
pe_checks "$TARGET_DIR/$TRIPLE/release/scancraft.exe" | tee "$OUT/pe-checks.txt"
echo "done: $OUT"
