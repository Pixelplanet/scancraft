#!/bin/bash
# Silent install / uninstall smoke test of ScanCraft-Setup-<version>.exe under Wine, in the Wine
# container that build_windows.sh uses. Checks the install folder, the file-type registry keys and
# the Apps entry, then the uninstaller; user data (recordings, projects) is not created by this.
#
#   docker run --rm --entrypoint /bin/bash --user "$(id -u):$(id -g)" \
#     -v "$HOME/dist-windows:$HOME/dist-windows:ro" -v "$PWD/packaging/cross/test_installer_wine.sh:/test.sh:ro" \
#     scottyhardy/docker-wine@sha256:c61cfc490aaee10b96782b88733a0f3d0e7b425d93b4e96617d9ab9a2b6bcfd2 \
#     /test.sh "$HOME/dist-windows/ScanCraft-Setup-0.3.0.exe"
#
# The argument is the setup's path inside the container (the same host path, mounted there).
# Needs an X display: this script starts its own Xvfb (Inno Setup's wizard does not run headless).
set -u
setup="${1:?usage: test_installer_wine.sh <path to ScanCraft-Setup-x.y.z.exe>}"
export HOME=/tmp/h WINEPREFIX=/tmp/h/prefix WINEDEBUG=-all
mkdir -p "$HOME"
Xvfb :99 -screen 0 1280x1024x24 -nolisten tcp >/dev/null 2>&1 &
export DISPLAY=:99
sleep 2
winesetup="Z:$(printf '%s' "$setup" | sed 's#/#\\#g')"
timeout 300 wine "$winesetup" /VERYSILENT /SUPPRESSMSGBOXES /CURRENTUSER /NORESTART \
    '/DIR=Z:\tmp\h\app' /TASKS=assoc,desktopicon '/LOG=Z:\tmp\h\setup.log'
echo "SETUP_EXIT=$?"
echo "install folder: $(ls /tmp/h/app 2>&1 | tr '\n' ' ')"
timeout 60 wine reg query 'HKCU\Software\Classes\.scancraft' 2>/dev/null | tr -d '\r' | grep -i "ScanCraft.Project"
timeout 60 wine reg query 'HKCU\Software\Microsoft\Windows\CurrentVersion\Uninstall\{8E93F3BA-9825-421A-999D-D4720BAAE22B}_is1' /v DisplayName 2>/dev/null | tr -d '\r' | grep DisplayName
timeout 300 wine 'Z:\tmp\h\app\unins000.exe' /VERYSILENT /SUPPRESSMSGBOXES /NORESTART '/LOG=Z:\tmp\h\uninst.log'
echo "UNINSTALL_EXIT=$?"
sleep 3
echo "after uninstall: $(ls /tmp/h/app 2>&1 | tr '\n' ' ')"
timeout 60 wine reg query 'HKCU\Software\Classes\.scancraft' >/dev/null 2>&1 && echo "file type key still present" || echo "file type key removed"
wineserver -k 2>/dev/null
kill %1 2>/dev/null
echo TEST_DONE
