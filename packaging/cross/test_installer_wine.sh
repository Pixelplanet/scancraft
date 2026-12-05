#!/bin/bash
# Silent install / uninstall smoke test of ScanCraft-Setup-<version>.exe under the same Wine that
# build_windows.sh uses (WineHQ, packaging/cross/setup_wine.sh). Checks the install folder, the
# file-type registry keys and the Apps entry, then the uninstaller; user data (recordings,
# projects) is not created by this.
#
#   packaging/cross/test_installer_wine.sh ~/dist-windows/ScanCraft-Setup-0.3.0.exe
#
# Uses $WINE, else $CACHE/winehq/bin/wine, else `wine` in PATH, and the prefix that
# packaging/cross/setup_wine.sh created (making a second prefix costs minutes); override with
# WINEPREFIX.
set -u
setup="${1:?usage: test_installer_wine.sh <path to ScanCraft-Setup-x.y.z.exe>}"
CACHE="${CACHE:-$HOME/.cache/scancraft-windows}"
if [ -n "${WINE:-}" ]; then wine_bin="$WINE"
elif [ -x "$CACHE/winehq/bin/wine" ]; then wine_bin="$CACHE/winehq/bin/wine"
else wine_bin="$(command -v wine)"; fi
[ -n "$wine_bin" ] || { echo "no Wine; run packaging/cross/setup_wine.sh" >&2; exit 1; }
setup="$(cd "$(dirname "$setup")" && pwd)/$(basename "$setup")"
WINE_DIR="$(dirname "$wine_bin")"
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/wine_guard.sh"
wine_check_host_libs || exit 1

export WINEPREFIX="${WINEPREFIX:-$CACHE/winehq/prefix}"
export WINEDEBUG=-all WINEDLLOVERRIDES='mscoree,mshtml='
[ -f "$WINEPREFIX/drive_c/windows/syswow64/kernel32.dll" ] || {
    echo "no ready Wine prefix at $WINEPREFIX; run packaging/cross/setup_wine.sh" >&2; exit 1; }
app="$WINEPREFIX/drive_c/ScanCraftTest"
rm -rf "$app"

# Inno Setup's wizard needs a display even when silent. -displayfd lets Xvfb pick a free display
# number (a fixed :98 would silently fail if another build already has it).
if [ -z "${DISPLAY:-}" ]; then
    dispfile="$(mktemp)"
    Xvfb -displayfd 3 -screen 0 1280x1024x24 -nolisten tcp 3>"$dispfile" >/dev/null 2>&1 &
    xvfb=$!
    for _ in $(seq 1 100); do
        [ -s "$dispfile" ] && break
        kill -0 "$xvfb" 2>/dev/null || break
        sleep 0.1
    done
    if [ -s "$dispfile" ]; then
        disp=":$(cat "$dispfile")"
        export DISPLAY="$disp"
    else
        rm -f "$dispfile"
        echo "Xvfb did not start; install xvfb or set DISPLAY" >&2; exit 1
    fi
    rm -f "$dispfile"
fi
trap '[ -n "${xvfb:-}" ] && kill "$xvfb" 2>/dev/null' EXIT

echo "wine: $("$wine_bin" --version)"
wine_guarded 300 "$wine_bin" "$setup" /VERYSILENT /SUPPRESSMSGBOXES /CURRENTUSER /NORESTART \
    "/DIR=C:\\ScanCraftTest" /TASKS=assoc,desktopicon "/LOG=C:\\setup.log"
setup_rc=$?
echo "SETUP_EXIT=$setup_rc"
echo "install folder: $(ls "$app" 2>&1 | tr '\n' ' ')"
# Post-install checks, each status kept for the verdict (no pipeline: the guard's 124/125 and a
# missing key must count). 0 = the expected value is there; anything else fails the test.
assoc_rc=0
out="$(wine_guarded 60 "$wine_bin" reg query 'HKCU\Software\Classes\.scancraft' 2>/dev/null)" || assoc_rc=$?
out="${out//$'\r'/}"
if [ "$assoc_rc" = 0 ]; then grep -i "ScanCraft.Project" <<<"$out" || assoc_rc=1; fi
[ "$assoc_rc" = 0 ] || echo "file type key NOT found after install (status $assoc_rc)"
apps_rc=0
out="$(wine_guarded 60 "$wine_bin" reg query 'HKCU\Software\Microsoft\Windows\CurrentVersion\Uninstall\{8E93F3BA-9825-421A-999D-D4720BAAE22B}_is1' /v DisplayName 2>/dev/null)" || apps_rc=$?
out="${out//$'\r'/}"
if [ "$apps_rc" = 0 ]; then grep DisplayName <<<"$out" || apps_rc=1; fi
[ "$apps_rc" = 0 ] || echo "Apps entry NOT found after install (status $apps_rc)"
wine_guarded 300 "$wine_bin" 'C:\ScanCraftTest\unins000.exe' /VERYSILENT /SUPPRESSMSGBOXES /NORESTART '/LOG=C:\uninst.log'
uninst_rc=$?
echo "UNINSTALL_EXIT=$uninst_rc"
sleep 3
echo "after uninstall: $(ls "$app" 2>&1 | tr '\n' ' ')"
# reg query: 0 = key there, 1 = key missing; 124/125 (guard: timeout / Wine stopped) is no answer.
key_rc=0
wine_guarded 60 "$wine_bin" reg query 'HKCU\Software\Classes\.scancraft' >/dev/null 2>&1 || key_rc=$?
# "Removed" only means something when the key was seen after the install.
case "$key_rc" in
    0) echo "file type key still present";;
    1) if [ "$assoc_rc" = 0 ]; then echo "file type key removed"
       else echo "file type key absent after uninstall, but it was not seen after the install either"; fi;;
    *) echo "file type key check failed (wine_guarded status $key_rc)";;
esac
"$(dirname "$wine_bin")/wineserver" -k 2>/dev/null
echo TEST_DONE
[ "$setup_rc" = 0 ] && [ "$assoc_rc" = 0 ] && [ "$apps_rc" = 0 ] && [ "$uninst_rc" = 0 ] && [ "$key_rc" = 1 ] || {
    echo "TEST FAILED (setup $setup_rc, file type key after install $assoc_rc, Apps entry $apps_rc, uninstall $uninst_rc, key check after uninstall $key_rc)" >&2
    exit 1; }
