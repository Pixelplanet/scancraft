#!/usr/bin/env bash
# Sourced by setup_wine.sh, build_windows.sh and test_installer_wine.sh (not run on its own).
# Every start of Wine goes through these helpers so that a Wine that goes wrong ends with an
# error message after a time limit, never with the machine at its memory limit.
#
# Why this exists (docs/reports/2026-12-04-cross-build-wine.md): on a Linux host without the
# system library libfontconfig.so.1 the unpacked WineHQ Wine 11 crashes while it initialises its
# graphics layer (win32u, a call through a NULL pointer, right after it registered the fonts). No
# window station or desktop is created then, so every Wine process that needs the desktop starts
# a new `explorer.exe /desktop`, which fails the same way: 478 processes and 10 GB of memory in
# about a minute, and `wineboot` / `wineserver -w` never return.
#
#   wine_check_host_libs            fail early, with the apt command, if a Unix library is missing
#   wine_guarded SECONDS CMD...     run CMD with a time limit; stop all Wine and return non-zero
#                                   when it times out, when explorer.exe processes pile up
#                                   (> $WINE_MAX_EXPLORERS, default 6; a healthy run has 1) or
#                                   when less than $WINE_MIN_AVAIL_MB (default 1500) of memory is
#                                   available. Returns 124 on timeout, 125 on storm/low memory.
#   wine_kill_all                   wineserver -k, then SIGKILL for every Wine process of this user
#
# The caller sets WINE_DIR (the directory of the wine and wineserver binaries) and WINEPREFIX.
# These helpers stop every Wine process of the current user, not only those of one prefix.

wine_check_host_libs() {
    # Look in the library directories directly: ld.so.cache (ldconfig -p) is not complete on some
    # images, although dlopen finds the library.
    local missing=() lib d found
    for lib in libfontconfig.so.1 libfreetype.so.6; do
        found=
        for d in /usr/lib/x86_64-linux-gnu /lib/x86_64-linux-gnu /usr/lib64 /lib64 /usr/lib /lib \
                 /usr/local/lib; do
            [ -e "$d/$lib" ] && { found=1; break; }
        done
        [ -n "$found" ] || missing+=("$lib")
    done
    if [ "${#missing[@]}" -gt 0 ]; then
        {
            echo "Wine needs these system libraries and they are not installed: ${missing[*]}"
            echo "Without libfontconfig the unpacked Wine crashes at start and spawns explorer.exe"
            echo "processes until the machine is out of memory. Install them first:"
            echo "  sudo apt-get install -y libfontconfig1 libfreetype6"
        } >&2
        return 1
    fi
}

wine_kill_all() {
    local p exe
    if [ -n "${WINE_DIR:-}" ] && [ -x "$WINE_DIR/wineserver" ]; then
        timeout 10 "$WINE_DIR/wineserver" -k >/dev/null 2>&1 || true
        sleep 1
    fi
    for p in /proc/[0-9]*; do
        exe="$(readlink "$p/exe" 2>/dev/null)" || continue
        case "$exe" in
            */wineserver|*/wine-preloader|*/wine64-preloader|*/wine|*/wine64)
                kill -9 "${p#/proc/}" 2>/dev/null || true;;
        esac
        if [ -n "${WINE_DIR:-}" ]; then
            case "$exe" in "${WINE_DIR%/bin}"/*) kill -9 "${p#/proc/}" 2>/dev/null || true;; esac
        fi
    done
    return 0
}

wine_guarded() { # wine_guarded <seconds> <command...>
    local limit="$1"; shift
    local flag guard rc=0 reason
    flag="$(mktemp)"
    (
        while sleep 1; do
            n="$(pgrep -xc explorer.exe 2>/dev/null || true)"
            avail="$(awk '/^MemAvailable:/ {print int($2 / 1024)}' /proc/meminfo)"
            if [ "${n:-0}" -gt "${WINE_MAX_EXPLORERS:-6}" ]; then
                echo "$n explorer.exe processes (a healthy Wine has one)" > "$flag"
            elif [ "${avail:-99999}" -lt "${WINE_MIN_AVAIL_MB:-1500}" ]; then
                echo "only ${avail} MB of memory left" > "$flag"
            else
                continue
            fi
            wine_kill_all
            break
        done
    ) &
    guard=$!
    timeout --kill-after=10 "$limit" "$@" || rc=$?
    kill "$guard" 2>/dev/null || true
    wait "$guard" 2>/dev/null || true
    if [ -s "$flag" ]; then
        reason="$(cat "$flag")"; rm -f "$flag"
        wine_kill_all
        echo "Wine stopped: $reason (command: $*)" >&2
        echo "  see packaging/cross/README.md, Wine; first check: libfontconfig1 installed?" >&2
        return 125
    fi
    rm -f "$flag"
    if [ "$rc" = 124 ] || [ "$rc" = 137 ]; then
        wine_kill_all
        echo "Wine timed out after ${limit} s (command: $*); all Wine processes stopped" >&2
        return 124
    fi
    return "$rc"
}
