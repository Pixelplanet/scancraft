#!/usr/bin/env bash
# Builds the ScanCraft Windows release on Linux: scancraft.exe and the tools that
# packaging/windows/build_release.ps1 ships, the portable zip (same layout), and the Inno Setup
# installer compiled by ISCC.exe under Wine. Same outputs as the GitHub workflow, minus the
# unit-test run (run `cargo test --release --workspace` separately).
#
#   SCANCRAFT_ACCEPT_MSVC_LICENSE=1 packaging/cross/build_windows.sh   # MSVC target (default)
#   TARGET=gnu packaging/cross/build_windows.sh                        # mingw target
#   OUT=/data/dist packaging/cross/build_windows.sh                    # other output folder
#   SKIP_BUILD=1 packaging/cross/build_windows.sh                      # package what was built
#   ISCC=/path/to/ISCC.exe packaging/cross/build_windows.sh            # own Inno Setup 6
#   SKIP_INSTALLER=1 packaging/cross/build_windows.sh                  # zip only
#
# The MSVC target uses Microsoft's Windows SDK and MSVC C runtime, which cargo-xwin downloads
# from Microsoft under Microsoft's licence (https://go.microsoft.com/fwlink/?LinkId=2086102).
# The script only does that when the caller accepts the licence with
# SCANCRAFT_ACCEPT_MSVC_LICENSE=1; otherwise it says so and builds the GNU target instead.
#
# Steps are timed (see $OUT/timings.txt). Read packaging/cross/README.md first: prerequisites,
# what each step needs, cache tips.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
OUT="${OUT:-$HOME/dist-windows}"
TARGET_DIR="${TARGET_DIR:-$HOME/target}"
CACHE="${CACHE:-$HOME/.cache/scancraft-windows}"
TARGET="${TARGET:-msvc}"
CARGO_XWIN_VERSION="${CARGO_XWIN_VERSION:-0.24.2}"
CARGO_XWIN_SHA256="${CARGO_XWIN_SHA256:-b17075336a26dbbb11e6ad02c91b198da175f2fab7e252ca60cce532ab61337d}"
# The Windows SDK and CRT are requested by exact version (no floating "latest"): the VS 17
# channel manifest still lists them, so a fresh cache downloads these and not a newer set. The
# versions are checked against the cache after the build; a cache with different payloads is
# refused rather than built with silently.
XWIN_VERSION="${XWIN_VERSION:-17}"
XWIN_SDK_VERSION="${XWIN_SDK_VERSION:-10.0.26100}"
XWIN_CRT_VERSION="${XWIN_CRT_VERSION:-14.44.17.14}"
INNO_VERSION="${INNO_VERSION:-6.7.4}"
INNO_SHA256="${INNO_SHA256:-a549929319f9120716677c685535ca4671e4b937b5fdc87e2585f32d8eb30e8c}"
# The official download link on jrsoftware.org/isdl.php for 6.7.4 (the 6.x line ends there;
# 7.x has its own x86/x64 files and is not what build_release.ps1 uses).
INNO_URL="${INNO_URL:-https://github.com/jrsoftware/issrc/releases/download/is-6_7_4/innosetup-$INNO_VERSION.exe}"
# Last resort only (WINE_MODE=docker): a community image with a working 32-bit Wine.
WINE_IMAGE="${WINE_IMAGE:-scottyhardy/docker-wine@sha256:c61cfc490aaee10b96782b88733a0f3d0e7b425d93b4e96617d9ab9a2b6bcfd2}"
mkdir -p "$OUT" "$CACHE"
timings="$OUT/timings.txt"
: > "$timings"

step() { # step <name> <command...>: runs it and records the wall time
    local name="$1"; shift
    local t0 t1
    echo "== $name"
    t0=$(date +%s)
    # Never call step() from an `if`/`&&`/`||` list: bash turns errexit off for the whole call
    # then, so a command inside the step could fail and the step would still look successful.
    "$@"
    t1=$(date +%s)
    printf '%-28s %5d s\n' "$name" "$((t1 - t0))" | tee -a "$timings"
}

need() { command -v "$1" >/dev/null 2>&1 || { echo "missing tool: $1 ($2)" >&2; exit 1; }; }

# Which target: MSVC unless asked for GNU or the Microsoft licence is not accepted.
pick_target() {
    if [ "$TARGET" = gnu ]; then echo gnu; return; fi
    if [ "$TARGET" != msvc ]; then echo "TARGET must be msvc or gnu (got '$TARGET')" >&2; exit 2; fi
    if [ "${SCANCRAFT_ACCEPT_MSVC_LICENSE:-}" != 1 ]; then
        cat >&2 <<'EOF'
build_windows.sh: not building for MSVC, because the MSVC target downloads Microsoft's Windows
SDK and C runtime from Microsoft under Microsoft's licence and nobody accepted it.
Set SCANCRAFT_ACCEPT_MSVC_LICENSE=1 to accept it (https://go.microsoft.com/fwlink/?LinkId=2086102),
or build the GNU target on purpose with TARGET=gnu. Falling back to the GNU target now.
EOF
        echo gnu
        return
    fi
    echo msvc
}

TRIPLE_TARGET="$(pick_target)"
if [ "$TRIPLE_TARGET" = msvc ]; then TRIPLE=x86_64-pc-windows-msvc; else TRIPLE=x86_64-pc-windows-gnu; fi
echo "target: $TRIPLE"

prereqs() {
    . "$HOME/.cargo/env" 2>/dev/null || true
    need cargo "Rust, see .agent-pool/setup.sh"
    need python3 "for the zip helper"
    rustup target add "$TRIPLE" >/dev/null
    if [ "$TRIPLE_TARGET" = msvc ]; then
        # Debian's clang package keeps clang-cl in /usr/lib/llvm-<ver>/bin, not in /usr/bin.
        if ! command -v clang-cl >/dev/null 2>&1; then
            local d
            for d in /usr/lib/llvm-*/bin; do
                [ -x "$d/clang-cl" ] && export PATH="$d:$PATH" && break
            done
        fi
        need clang-cl "apt: clang (cargo-xwin compiles C/C++ with clang-cl)"
        need lld-link "apt: lld"
        need llvm-rc "apt: llvm (LLVM's resource compiler; winresource uses it for the icon)"
    else
        need x86_64-w64-mingw32-gcc "apt: mingw-w64"
        need x86_64-w64-mingw32-windres "apt: binutils-mingw-w64"
    fi
    if [ -z "${SKIP_INSTALLER:-}" ] && [ "${WINE_MODE:-auto}" = native ]; then need wine "apt: winehq-stable"; fi
}

# cargo-xwin: the pinned GitHub release binary for x86_64 Linux, checked against its SHA-256.
cargo_xwin() {
    if [ -n "${CARGO_XWIN:-}" ]; then echo "cargo-xwin=$CARGO_XWIN"; return; fi
    local dir="$CACHE/cargo-xwin-$CARGO_XWIN_VERSION" bin="$CACHE/cargo-xwin-$CARGO_XWIN_VERSION/cargo-xwin"
    if [ ! -x "$bin" ]; then
        local tgz="$CACHE/cargo-xwin-$CARGO_XWIN_VERSION.tar.gz"
        # An interrupted download (or a changed file) must not be reused just because the name
        # exists: verify what is there, and only then leave it in place. Downloads go to .tmp.
        if [ -f "$tgz" ] && ! echo "$CARGO_XWIN_SHA256  $tgz" | sha256sum -c --quiet -; then
            echo "cached cargo-xwin archive is incomplete or does not match the pinned SHA-256; downloading it again" >&2
            rm -f "$tgz"
        fi
        if [ ! -f "$tgz" ]; then
            if ! curl -sSfL --retry 3 -o "$tgz.tmp" \
                "https://github.com/rust-cross/cargo-xwin/releases/download/v$CARGO_XWIN_VERSION/cargo-xwin-v$CARGO_XWIN_VERSION.x86_64-unknown-linux-musl.tar.gz"; then
                rm -f "$tgz.tmp"
                echo "could not download cargo-xwin $CARGO_XWIN_VERSION" >&2
                exit 1
            fi
            if ! echo "$CARGO_XWIN_SHA256  $tgz.tmp" | sha256sum -c --quiet -; then
                rm -f "$tgz.tmp"
                echo "cargo-xwin download does not match the pinned SHA-256; refusing to use it" >&2
                exit 1
            fi
            mv "$tgz.tmp" "$tgz"
        fi
        rm -rf "$dir"; mkdir -p "$dir"
        tar xzf "$tgz" -C "$dir"
    fi
    CARGO_XWIN="$bin"
    echo "cargo-xwin=$CARGO_XWIN ($("$bin" --version 2>/dev/null || echo "$CARGO_XWIN_VERSION"))"
}

build() {
    export CARGO_TARGET_DIR="$TARGET_DIR"
    export CARGO_INCREMENTAL=0
    # Static C runtime like build_release.ps1: runs without a redistributable.
    export RUSTFLAGS="-C target-feature=+crt-static"
    cd "$repo"
    if [ "$TRIPLE_TARGET" = msvc ]; then
        cargo_xwin
        export XWIN_CACHE_DIR="${XWIN_CACHE_DIR:-$CACHE/xwin}"
        # The licence was accepted by the caller (pick_target); xwin itself does not prompt in
        # this version, the XWIN_ACCEPT_LICENSE variable documents the decision for its tooling.
        export XWIN_ACCEPT_LICENSE=1
        # x86_64 only (the default x86_64 aarch64 would download the SDK for both); exact SDK
        # and CRT versions so a fresh cache does not follow Microsoft's "latest" over time.
        local cargo_cmd=("$CARGO_XWIN" build --xwin-arch x86_64 --xwin-version "$XWIN_VERSION" \
            --xwin-sdk-version "$XWIN_SDK_VERSION" --xwin-crt-version "$XWIN_CRT_VERSION")
    else
        export CARGO_TARGET_X86_64_PC_WINDOWS_GNU_LINKER=x86_64-w64-mingw32-gcc
        local cargo_cmd=(cargo build)
    fi
    "${cargo_cmd[@]}" --release --target "$TRIPLE" -p scancraft -j"$(nproc)"
    # The tools build_release.ps1 ships (its $tools list).
    "${cargo_cmd[@]}" --release --target "$TRIPLE" -p scancraft-driver-revopoint -j"$(nproc)" \
        --example mode_check --example live_scan --example stream_probe
    "${cargo_cmd[@]}" --release --target "$TRIPLE" -p scancraft-align -j"$(nproc)" --example merge_ply
    if [ -f crates/scancraft-mesh/examples/solid_ply.rs ]; then
        "${cargo_cmd[@]}" --release --target "$TRIPLE" -p scancraft-mesh -j"$(nproc)" --example solid_ply
    fi
    # cargo-xwin returns early when its DONE marker lists the requested architectures, without
    # looking at the requested versions, so a cache filled by an older run would be used silently.
    # Check what it actually holds and refuse a mismatched cache.
    if [ "$TRIPLE_TARGET" = msvc ]; then xwin_check_cache; fi
}

# Resolved SDK/CRT versions of the xwin cache (empty when there is no cache yet).
xwin_cached_sdk() {
    sed -n 's/^Win[0-9][0-9]*SDK_\([0-9][0-9.]*\)_.*/\1/p' \
        "${XWIN_CACHE_DIR:-$CACHE/xwin}/xwin/DONE" 2>/dev/null | head -1
}
xwin_cached_crt() {
    sed -n 's/^Microsoft\.VC\.\([0-9][0-9.]*\)\.CRT\..*/\1/p' \
        "${XWIN_CACHE_DIR:-$CACHE/xwin}/xwin/DONE" 2>/dev/null | head -1
}
xwin_check_cache() {
    local sdk crt done="${XWIN_CACHE_DIR:-$CACHE/xwin}/xwin/DONE"
    [ -f "$done" ] || {
        echo "WARNING: cargo-xwin did not write $done; cannot tell which SDK/CRT it used" >&2; return 1; }
    sdk="$(xwin_cached_sdk)"; crt="$(xwin_cached_crt)"
    echo "xwin cache: SDK $sdk, CRT $crt"
    if [ "$sdk" != "$XWIN_SDK_VERSION" ] || [ "$crt" != "$XWIN_CRT_VERSION" ]; then
        echo "WARNING: the xwin cache holds SDK '$sdk' / CRT '$crt', not the pinned SDK" \
            "'$XWIN_SDK_VERSION' / CRT '$XWIN_CRT_VERSION'. Delete ${XWIN_CACHE_DIR:-$CACHE/xwin}" \
            "to fetch the pinned versions, or set XWIN_SDK_VERSION/XWIN_CRT_VERSION to the cached" \
            "ones on purpose." >&2
        return 1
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

# --- Wine and Inno Setup ---------------------------------------------------------------
# Wine chosen by $WINE, else the copy packaging/cross/setup_wine.sh unpacks into $CACHE, else
# whatever `wine` is in PATH. WINE_MODE=docker uses the Docker image instead (last resort).
wine_pick() {
    if [ -n "${WINE:-}" ]; then echo "$WINE"; return; fi
    if [ -x "$CACHE/winehq/bin/wine" ]; then echo "$CACHE/winehq/bin/wine"; return; fi
    command -v wine 2>/dev/null || true
}
WINE_BIN="$(wine_pick)"
# Every Wine start below runs under a time limit and an explorer.exe / memory watchdog.
WINE_DIR="${WINE_BIN:+$(dirname "$WINE_BIN")}"
. "$here/wine_guard.sh"
if [ -z "$WINE_BIN" ] && [ "${WINE_MODE:-auto}" != docker ]; then
    echo "no Wine found; run packaging/cross/setup_wine.sh (or set WINE=/path/to/wine)" >&2
fi
export WINEPREFIX="${WINEPREFIX:-$CACHE/winehq/prefix}"
export WINEDLLOVERRIDES="${WINEDLLOVERRIDES:-mscoree,mshtml=}"
export WINEDEBUG="${WINEDEBUG:--all}"
# The Inno Setup installer (and ISCC's wizard-less run) needs an X display even when silent: with
# no DISPLAY the installer exits at once and creates nothing. A private Xvfb, as the smoke test.
# -displayfd lets Xvfb pick a free display number, so parallel builds on one machine cannot end
# up on each other's server (a fixed :97 would silently fail and talk to the other one).
if [ -z "${DISPLAY:-}" ] && [ -z "${SKIP_INSTALLER:-}" ] && command -v Xvfb >/dev/null 2>&1; then
    xvfb_file="$OUT/.xvfb-display"
    rm -f "$xvfb_file"
    Xvfb -displayfd 3 -screen 0 1280x1024x24 -nolisten tcp 3>"$xvfb_file" >/dev/null 2>&1 &
    xvfb_pid=$!
    for _ in $(seq 1 100); do
        [ -s "$xvfb_file" ] && break
        kill -0 "$xvfb_pid" 2>/dev/null || break
        sleep 0.1
    done
    if [ -s "$xvfb_file" ]; then
        xvfb_display=":$(cat "$xvfb_file")"
        export DISPLAY="$xvfb_display"
        echo "Xvfb on DISPLAY=$xvfb_display"
    else
        echo "WARNING: Xvfb did not start; the installer will not be built without a display" >&2
    fi
    rm -f "$xvfb_file"
    trap '[ -n "${xvfb_pid:-}" ] && kill "$xvfb_pid" 2>/dev/null' EXIT
fi

# Inno Setup 6 compiler: $ISCC if set, else the official installer unpacked into the Wine prefix.
fetch_iscc() {
    if [ -n "${ISCC:-}" ]; then echo "ISCC=$ISCC"; return; fi
    [ -n "$WINE_BIN" ] || {
        echo "no native Wine to install Inno Setup: set ISCC=/path/to/ISCC.exe (WINE_MODE=docker runs it)" >&2
        return 1; }
    wine_check_host_libs || return 1
    [ -f "$WINEPREFIX/drive_c/windows/syswow64/kernel32.dll" ] || {
        echo "no ready Wine prefix at $WINEPREFIX; run packaging/cross/setup_wine.sh" >&2; return 1; }
    local exe="$CACHE/innosetup-$INNO_VERSION.exe"
    local dir="$WINEPREFIX/drive_c/InnoSetup$INNO_VERSION"
    local iscc="$WINEPREFIX/drive_c/InnoSetup$INNO_VERSION/ISCC.exe"
    # The marker is written only after an install that ended with status 0 and left ISCC.exe: a
    # stopped install (time limit, watchdog) can leave ISCC.exe in a half-written folder, which must
    # not be taken for a finished install by this or any later run.
    local marker="$dir/.scancraft-install-complete"
    if [ ! -f "$iscc" ] || [ ! -f "$marker" ]; then
        if [ ! -f "$exe" ]; then
            curl -sSfL --retry 3 -o "$exe.tmp" "$INNO_URL"
            echo "$INNO_SHA256  $exe.tmp" | sha256sum -c --quiet - || {
                echo "Inno Setup download does not match the pinned SHA-256; refusing to use it" >&2
                rm -f "$exe.tmp"; return 1; }
            mv "$exe.tmp" "$exe"
        fi
        echo "installing Inno Setup $INNO_VERSION into $WINEPREFIX"
        rm -rf "$dir"   # a folder without the marker is a stopped install: start clean
        local rc=0
        wine_guarded "${WINE_INNO_TIMEOUT:-300}" "$WINE_BIN" "$exe" /VERYSILENT /SUPPRESSMSGBOXES \
            /NORESTART /SP- "/DIR=C:\\InnoSetup$INNO_VERSION" >/dev/null 2>&1 || rc=$?
        if [ "$rc" != 0 ] || [ ! -f "$iscc" ]; then
            rm -rf "$dir"
            if [ "$rc" != 0 ]; then
                echo "Inno Setup install failed (status $rc; 124 = time limit, 125 = Wine stopped by the watchdog); removed $dir" >&2
            else
                echo "Inno Setup installer did not create $iscc" >&2
            fi
            return 1
        fi
        : > "$marker"
    fi
    ISCC="$iscc"
    echo "ISCC=$ISCC (Inno Setup $INNO_VERSION, $("$WINE_BIN" --version 2>/dev/null))"
}

# Runs ISCC.exe (32-bit Windows program). Native Wine by default; the Docker image only when
# WINE_MODE=docker, or when there is no native Wine at all (with ISCC= pointing at a compiler).
use_docker() { [ "${WINE_MODE:-auto}" = docker ] || { [ "${WINE_MODE:-auto}" = auto ] && [ -z "$WINE_BIN" ]; }; }

iscc_run() { # iscc_run <args...>
    local iscc_dir
    iscc_dir="$(dirname "$ISCC")"
    if use_docker; then
        # Docker mode has the time limit (ISCC_TIMEOUT) but not wine_guard.sh's watchdog: the Wine
        # processes live in the container, outside the host's view of the prefix. When the limit
        # expires the container is removed by name (killing the docker client alone can leave it
        # running); --init forwards the client's signal to Wine inside.
        local name="scancraft-iscc-$$-$RANDOM" limit="${ISCC_TIMEOUT:-600}" rc=0 t0=$SECONDS
        timeout --kill-after=10 "$limit" docker run --rm --init --name "$name" \
            --entrypoint /bin/bash --user "$(id -u):$(id -g)" \
            -v "$iscc_dir:$iscc_dir:ro" -v "$OUT:$OUT" -v "$repo:$repo:ro" \
            -e WINEDEBUG=-all -e HOME=/tmp/h -e WINEPREFIX=/tmp/h/prefix \
            "$WINE_IMAGE" -c 'mkdir -p "$HOME"; wine "$@"' _ "$ISCC" "$@" || rc=$?
        if [ "$rc" = 124 ] || { [ "$rc" = 137 ] && [ $((SECONDS - t0)) -ge "$limit" ]; }; then
            docker rm -f "$name" >/dev/null 2>&1 || true
            echo "ISCC (Docker) timed out after $limit s; container $name removed" >&2
            return 124
        fi
        return "$rc"
    else
        wine_guarded "${ISCC_TIMEOUT:-600}" "$WINE_BIN" "$ISCC" "$@"
    fi
}
winpath() { # host absolute path -> Windows path as seen by the Wine that iscc_run starts
    if use_docker; then
        printf 'Z:%s\n' "$(printf '%s' "$1" | sed 's#/#\\#g')"
    else
        wine_guarded 60 "$WINE_DIR/winepath" -w "$1"
    fi
}

installer() {
    # Runs in an `if` (errexit is off here), so every status is checked by hand. A failed or stopped
    # ISCC (124 = time limit; 125 = watchdog with native Wine, docker run's own error in Docker mode)
    # may leave a truncated setup: it is deleted, so that no later step (checksums, upload) can take
    # it for this build's installer.
    local version name stage work license setup stage_w out_w license_w iss_w rc=0 why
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
    } > "$license" || { echo "could not write $license" >&2; rm -rf "$work"; return 1; }
    # Each Windows path on its own, checked: a winepath stopped by the guard prints nothing, and
    # ISCC must not start with an empty /DStageDir= or /DOutDir=.
    stage_w="$(winpath "$stage")" && [ -n "$stage_w" ] \
        && out_w="$(winpath "$OUT")" && [ -n "$out_w" ] \
        && license_w="$(winpath "$license")" && [ -n "$license_w" ] \
        && iss_w="$(winpath "$repo/packaging/windows/scancraft.iss")" && [ -n "$iss_w" ] \
        || { echo "winepath failed; ISCC not started" >&2; rm -rf "$work"; return 1; }
    iscc_run /Q "/DAppVersion=$version" "/DStageDir=$stage_w" "/DOutDir=$out_w" \
        "/DLicenseFile=$license_w" "$iss_w" || rc=$?
    rm -rf "$work"
    if [ "$rc" != 0 ]; then
        rm -f "$setup"
        # Docker mode has no watchdog: there 125 is docker run failing itself (daemon, image, name).
        if use_docker; then why="125 = docker run failed (daemon, image or container name)"
        else why="125 = Wine stopped by the watchdog"; fi
        echo "ISCC failed (status $rc; 124 = time limit, $why); no installer" >&2
        return 1
    fi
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

# Quick checks that need no Windows: PE machine/subsystem, imports, the icon and version
# resource (every frame of packaging/icons/scancraft.ico), the embedded git commit.
pe_checks() {
    local exe="$1" objdump t status=0
    # llvm-objdump comes with the MSVC prerequisites; mingw's objdump with the GNU ones.
    if command -v llvm-objdump >/dev/null 2>&1; then objdump=llvm-objdump; else objdump=x86_64-w64-mingw32-objdump; fi
    # The dump goes to files first: `objdump ... | grep -q` lets grep exit early, objdump then
    # dies of SIGPIPE and pipefail turns a present item into a failed check.
    t="$(mktemp -d)"
    if ! "$objdump" -f "$exe" > "$t/file" 2>&1; then
        echo "WARNING: $objdump could not read $exe"; rm -rf "$t"; return 1
    fi
    grep -E "file format" "$t/file" || true
    grep -qE "(coff|pei)-x86-64" "$t/file" || { echo "WARNING: not an x86-64 PE file"; status=1; }
    if ! "$objdump" -p "$exe" > "$t/pe" 2>&1; then
        echo "WARNING: $objdump -p failed on $exe"; rm -rf "$t"; return 1
    fi
    grep -m1 -E "^[[:space:]]*Magic" "$t/pe" || true
    grep -m1 -E "^[[:space:]]*Subsystem" "$t/pe" || true
    grep -qE "^[[:space:]]*Magic[[:space:]]+020b" "$t/pe" \
        || { echo "WARNING: not PE32+ (Magic 020b)"; status=1; }
    grep -qE "^[[:space:]]*Subsystem[[:space:]]+00000002" "$t/pe" \
        || { echo "WARNING: not a Windows GUI program (Subsystem 00000002)"; status=1; }
    echo "imports:"; awk '/DLL Name/{print "  " $3}' "$t/pe" | sort -u
    if grep -qiE 'DLL Name: (VCRUNTIME|MSVCP|api-ms-win-crt)' "$t/pe"; then
        echo "WARNING: C runtime is imported dynamically (crt-static missing?)"; status=1
    else
        echo "no dynamic MSVC/UCRT imports (static C runtime)"
    fi
    if strings -el "$exe" > "$t/strings" 2>/dev/null && grep -qx "ScanCraft" "$t/strings"; then
        echo "version resource: ProductName/FileDescription present"
    else
        echo "WARNING: no ProductName/FileDescription string (version resource missing?)"; status=1
    fi
    if "$objdump" -h "$exe" > "$t/sections" 2>&1 && grep -q "\.rsrc" "$t/sections"; then
        echo ".rsrc section present"
    else
        echo "WARNING: no .rsrc section"; status=1
    fi
    icon_check "$exe" || status=1
    local sha; sha="$(git -C "$repo" rev-parse HEAD)"
    if grep -a -q "$sha" "$exe"; then echo "git commit embedded: $sha"; else echo "WARNING: git commit $sha not found in the exe"; status=1; fi
    rm -rf "$t"
    return "$status"
}

# Every frame of the .ico must be in the exe's icon group (RT_GROUP_ICON / RT_ICON resources).
icon_check() {
    local exe="$1" ico="$repo/packaging/icons/scancraft.ico"
    python3 -I - "$ico" "$exe" <<'PY'
import re, struct, subprocess, sys
ico, exe = sys.argv[1], sys.argv[2]
d = open(ico, "rb").read()
count = struct.unpack("<H", d[4:6])[0]
wanted = []
for i in range(count):
    w, h, _c, _r, _p, bpp, _sz, _off = struct.unpack("<BBBBHHII", d[6 + 16 * i:22 + 16 * i])
    wanted.append((w or 256, h or 256, bpp))
try:
    proc = subprocess.run(["llvm-readobj", "--coff-resources", exe], capture_output=True, text=True)
except FileNotFoundError:
    print("WARNING: llvm-readobj not found; cannot check the icon (apt: llvm)")
    sys.exit(1)
if proc.returncode != 0:
    print(f"WARNING: llvm-readobj failed on {exe}: {proc.stderr.strip()}")
    sys.exit(1)
out = proc.stdout
# The RT_ICON (ID 3) resource table, one entry per image; each image's bytes as DataSize.
m = re.search(r"Type: ICON \(ID 3\) \[", out)
sizes = []
if m:
    block = out[m.end():]
    nxt = re.search(r"\n  Type: ", block)
    if nxt:
        block = block[:nxt.start()]
    sizes = sorted(int(x) for x in re.findall(r"DataSize: (\d+)", block))
want_sizes = sorted(struct.unpack("<I", d[14 + 16 * i:18 + 16 * i])[0] for i in range(count))
print(f"icon: {count} frames in the .ico, {len(sizes)} RT_ICON resources in the exe, "
      f"frames (w x h x bpp): {', '.join('%dx%d/%d' % f for f in wanted)}")
if sizes != want_sizes:
    print(f"WARNING: the exe's icon frames {sizes} differ from the .ico's {want_sizes}")
    sys.exit(1)
PY
}

prereqs
# Before the long steps (SDK download, cross build): a host that cannot run Wine would build for
# ten minutes and then find that the installer cannot be made.
if [ -z "${SKIP_INSTALLER:-}" ] && ! use_docker; then
    wine_check_host_libs || { echo "(SKIP_INSTALLER=1 builds the zip without Wine)" >&2; exit 1; }
fi
if [ -z "${SKIP_BUILD:-}" ]; then step "cargo build (release)" build; fi
step "zip" stage_zip >/dev/null
# The installer is optional: without a working Wine the zip still ships (see README.md). But an
# older run's setup must never stay behind as if it belonged to this build: delete it before
# trying, so a failed fetch_iscc leaves no installer at all rather than the previous commit's.
installer_ok=0
if [ -z "${SKIP_INSTALLER:-}" ]; then
    version="$(sed -n 's/^version *= *"\([^"]*\)".*/\1/p' "$repo/Cargo.toml" | head -1)"
    rm -f "$OUT/ScanCraft-Setup-$version.exe"
    if fetch_iscc; then
        # Not through step(): a failed ISCC must not end a zip-only build, and step() must never
        # run in a condition (errexit would be off inside it). installer() ends with its own
        # check that the setup exists.
        installer_t0=$(date +%s)
        if installer >/dev/null; then installer_ok=1; fi
        installer_t1=$(date +%s)
        printf '%-28s %5d s\n' "installer (ISCC under wine)" "$((installer_t1 - installer_t0))" \
            | tee -a "$timings"
    fi
fi
[ "$installer_ok" = 1 ] || echo "installer NOT built (SKIP_INSTALLER or ISCC/wine failed); zip only" | tee -a "$timings"
step "checksums" checksums
# pe_checks returns non-zero for any missing or wrong item; it still prints the whole report.
pe_status=0
pe_checks "$TARGET_DIR/$TRIPLE/release/scancraft.exe" | tee "$OUT/pe-checks.txt" || pe_status=$?
# What this build is, for dev_release.sh and for whoever reads the artefacts later.
{
    echo "target: $TRIPLE"
    echo "commit: $(git -C "$repo" rev-parse HEAD)"
    if [ "$TRIPLE_TARGET" = msvc ]; then
        echo "xwin-version: $XWIN_VERSION"
        echo "xwin-sdk: $(xwin_cached_sdk)"
        echo "xwin-crt: $(xwin_cached_crt)"
    fi
    echo "inno: ${INNO_VERSION:-}"
    echo "wine: $([ -n "$WINE_BIN" ] && "$WINE_BIN" --version 2>/dev/null || echo "")"
    echo "wine-mode: $([ "${WINE_MODE:-auto}" = docker ] && echo docker || echo native)"
} > "$OUT/build-info.txt"
if [ "$pe_status" != 0 ]; then
    echo "PE checks FAILED (see $OUT/pe-checks.txt); the artefacts must not be published" >&2
    exit 1
fi
echo "done: $OUT (target $TRIPLE)"
