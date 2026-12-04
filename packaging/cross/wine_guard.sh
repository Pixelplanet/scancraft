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
#   wine_guarded SECONDS CMD...     run CMD with a time limit and a watchdog (see below). Returns
#                                   CMD's own exit status; 124 when the time limit expired; 125
#                                   when the watchdog stopped Wine.
#   wine_kill_all                   wineserver -k for $WINEPREFIX, then SIGKILL for the Wine
#                                   processes of that prefix
#
# The watchdog looks once a second at the Wine processes of the prefix in $WINEPREFIX (trailing
# slashes do not matter; without a WINEPREFIX the watchdog is off and nothing is ever killed) and
# stops them when
#   - more than $WINE_MAX_EXPLORERS (default 6; a healthy Wine has 1) are `explorer.exe`, or
#   - they hold more than $WINE_MAX_RSS_MB (default 6000) of anonymous resident memory, or
#   - less than $WINE_MIN_AVAIL_MB (default 1500) of memory is available AND they hold more than
#     $WINE_LOW_MEM_RSS_MB (default 1500) of it (memory used by something else, for instance a
#     parallel cargo build, is not Wine's fault and never stops Wine).
#
# What counts as a Wine process: the executable's file name starts with `wine` (wine, wine64,
# wine-preloader, wineserver, ...) and its environment names the same WINEPREFIX. Nothing else is
# ever signalled, whatever directory Wine lives in (also /usr/bin/wine of an apt install).
# The caller's own shell, `timeout`, cargo, a second job's Wine in another prefix: never touched.

# stderr as it is when this file is sourced, for the messages: callers may redirect the stderr of
# the function call (`wine_guarded ... >/dev/null 2>&1`), the message must still reach the user.
exec {WG_ERR}>&2

wg_msg() { echo "$*" >&"$WG_ERR"; }

wine_check_host_libs() {
    # Look in the library directories directly: ld.so.cache (ldconfig -p) is not complete on some
    # images, although dlopen finds the library.
    # WINE_SKIP_LIB_CHECK=1: for testing the guard itself, or a Wine that brings its own libraries.
    [ -z "${WINE_SKIP_LIB_CHECK:-}" ] || return 0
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

# Prints "<pid> <anonymous resident kB> <comm>" for every Wine process of the prefix in $WINEPREFIX;
# nothing when WINEPREFIX is empty (the scan must never reach another user's or prefix's Wine).
# Anonymous memory (RssAnon), not the resident size: the shared Wine DLLs are mapped by every
# process and would be counted once per process.
# Bash builtins and /proc only (no pgrep: a minimal image may have no procps; few forks: this runs
# once a second, also while hundreds of processes exist).
# It runs in a subshell with errexit off: callers use `set -euo pipefail`, and a process that exits
# during the scan (ENOENT) or a foreign one (/proc/1/environ, EACCES) must skip that process, not
# end the scan.
wg_wine_procs() {
    (
        set +e
        want="${WINEPREFIX:-}"
        while [ "${want%/}" != "$want" ]; do want="${want%/}"; done   # also children carry it as written
        [ -n "$want" ] || exit 0
        for p in /proc/[0-9]*; do
            pid="${p#/proc/}"
            hit=
            { while IFS= read -r -d '' kv; do
                case "$kv" in
                    WINEPREFIX=*)
                        v="${kv#WINEPREFIX=}"
                        while [ "${v%/}" != "$v" ]; do v="${v%/}"; done
                        [ "$v" = "$want" ] && hit=1
                        break;;
                esac
            done < "$p/environ"; } 2>/dev/null
            [ -n "$hit" ] || continue
            exe="$(readlink "$p/exe" 2>/dev/null)" || continue
            case "${exe##*/}" in wine*) ;; *) continue;; esac
            comm=; rss=
            read -r comm 2>/dev/null < "$p/comm"
            { while read -r k v _; do [ "$k" = RssAnon: ] && { rss="$v"; break; }; done < "$p/status"; } 2>/dev/null
            if [ -z "$rss" ]; then   # kernel without RssAnon: resident pages
                { read -r _ pages _ < "$p/statm"; } 2>/dev/null
                rss=$(( ${pages:-0} * 4 ))
            fi
            echo "$pid $rss $comm"
        done
    )
}

wine_kill_all() {
    local pid rest
    [ -n "${WINEPREFIX:-}" ] || return 0   # no prefix named: nothing is ever killed
    if [ -n "${WINE_DIR:-}" ] && [ -x "$WINE_DIR/wineserver" ]; then
        timeout 10 "$WINE_DIR/wineserver" -k >/dev/null 2>&1 || true
        sleep 1
    fi
    while read -r pid rest; do
        [ "$pid" = "$$" ] || [ "$pid" = "${BASHPID:-}" ] || kill -9 "$pid" 2>/dev/null || true
    done < <(wg_wine_procs)
    return 0
}

wine_guarded() { # wine_guarded <seconds> <command...>
    local limit="$1"; shift
    local flag guard rc=0 reason kind t0
    flag="$(mktemp)"
    [ -n "${WINEPREFIX:-}" ] || wg_msg "wine_guarded: WINEPREFIX is not set, so the watchdog is off (only the ${limit} s time limit applies; nothing is killed)"
    (
        exec >/dev/null 2>&1 </dev/null
        set +e   # errexit of the caller must not end the loop
        [ -n "${WINEPREFIX:-}" ] || exit 0
        while sleep 1; do
            n=0; rss=0
            while read -r pid kb comm; do
                [ "$comm" = explorer.exe ] && n=$((n + 1))
                rss=$((rss + kb / 1024))
            done < <(wg_wine_procs)
            avail="$(awk '/^MemAvailable:/ {print int($2 / 1024)}' /proc/meminfo)"
            if [ "$n" -gt "${WINE_MAX_EXPLORERS:-6}" ]; then
                echo "storm|$n explorer.exe processes of the Wine prefix (a healthy Wine has one)" > "$flag.tmp" && mv "$flag.tmp" "$flag"
            elif [ "$rss" -gt "${WINE_MAX_RSS_MB:-6000}" ]; then
                echo "memory|the Wine processes use $rss MB" > "$flag.tmp" && mv "$flag.tmp" "$flag"
            elif [ "${avail:-99999}" -lt "${WINE_MIN_AVAIL_MB:-1500}" ] && [ "$rss" -gt "${WINE_LOW_MEM_RSS_MB:-1500}" ]; then
                echo "memory|only $avail MB of memory left and the Wine processes use $rss MB of it" > "$flag.tmp" && mv "$flag.tmp" "$flag"
            else
                continue
            fi
            wine_kill_all
            break
        done
    ) &
    guard=$!
    t0=$SECONDS
    timeout --kill-after=10 "$limit" "$@" {WG_ERR}>&- || rc=$?
    kill "$guard" 2>/dev/null || true
    wait "$guard" 2>/dev/null || true
    if [ -s "$flag" ]; then
        kind="$(cut -d'|' -f1 "$flag")"; reason="$(cut -d'|' -f2- "$flag")"; rm -f "$flag" "$flag.tmp"
        # A command that finished by itself with 0 before a memory-only trigger took effect is a
        # success; a storm is always reported (its Wine was stopped, whatever the command says).
        if [ "$kind" = memory ] && [ "$rc" = 0 ]; then return 0; fi
        wine_kill_all
        wg_msg "Wine stopped: $reason (command: $*)"
        if [ "$kind" = storm ]; then
            wg_msg "  see packaging/cross/README.md, Wine; first check: libfontconfig1 installed?"
        else
            wg_msg "  see packaging/cross/README.md, Wine (WINE_MAX_RSS_MB, WINE_MIN_AVAIL_MB)"
        fi
        return 125
    fi
    rm -f "$flag" "$flag.tmp"
    if [ "$rc" = 124 ] || { [ "$rc" = 137 ] && [ $((SECONDS - t0)) -ge "$limit" ]; }; then
        wine_kill_all
        wg_msg "Wine timed out after ${limit} s (command: $*)${WINEPREFIX:+; the Wine processes of the prefix were stopped}"
        return 124
    fi
    return "$rc"
}
