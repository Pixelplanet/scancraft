@echo off
rem Starts ScanCraft and, for scans whose project does not record them itself, writes the raw
rem stream of every scan to %LOCALAPPDATA%\ScanCraft\recordings (a folder you can write to, also
rem when ScanCraft is installed under Program Files). Streams are several MB per second: delete
rem recordings you no longer need. Set SCANCRAFT_RECORD_DIR beforehand to record elsewhere.
if not defined SCANCRAFT_RECORD_DIR set "SCANCRAFT_RECORD_DIR=%LOCALAPPDATA%\ScanCraft\recordings"
if not exist "%SCANCRAFT_RECORD_DIR%" mkdir "%SCANCRAFT_RECORD_DIR%"
start "" "%~dp0scancraft.exe" %*
