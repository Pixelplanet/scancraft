# Builds the Windows release: a portable zip and ScanCraft-Setup-<version>.exe, a classic installer
# made with Inno Setup 6 (scancraft.iss: install folder, for me / for all users, Start menu
# folder, desktop shortcut, file types, uninstaller under Settings > Apps).
#
#   powershell -ExecutionPolicy Bypass -File packaging\windows\build_release.ps1 -Out D:\scancraft-dist
#
# -Out       folder for the results (default: <repo>\target\dist). Keep it off small drives.
# -TargetDir CARGO_TARGET_DIR for the release build (default: <repo>\target\release-dist).
#            A full build needs several GB.
# -SkipBuild package the binaries already in -TargetDir.
# -Iscc      path of ISCC.exe (default: looked up in the usual Inno Setup 6 folders and PATH).
#            Without Inno Setup the old per-user IExpress installer (install.ps1, no options) is
#            built instead, with a warning. Inno Setup: https://jrsoftware.org/isinfo.php
param(
    [string]$Out,
    [string]$TargetDir,
    [switch]$SkipBuild,
    [string]$Iscc
)
$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
if (-not $Out) { $Out = Join-Path $repo 'target\dist' }
if (-not $TargetDir) { $TargetDir = Join-Path $repo 'target\release-dist' }
# Absolute paths: cargo, Compress-Archive and ISCC each resolve relative paths differently (ISCC
# against the .iss folder), so a relative -Out such as "dist" broke the installer step on CI.
function Resolve-Absolute([string]$path) {
    if (-not [System.IO.Path]::IsPathRooted($path)) { $path = Join-Path (Get-Location).Path $path }
    return [System.IO.Path]::GetFullPath($path)
}
$Out = Resolve-Absolute $Out
$TargetDir = Resolve-Absolute $TargetDir
$here = $PSScriptRoot

$version = (Select-String -Path (Join-Path $repo 'Cargo.toml') -Pattern '^version\s*=\s*"([^"]+)"' |
    Select-Object -First 1).Matches[0].Groups[1].Value
$date = Get-Date -Format 'yyyy-MM-dd'
$name = "scancraft-$version-windows-x64"
Write-Host "ScanCraft $version ($date) -> $Out"

$tools = @(
    @{ Package = 'scancraft-driver-revopoint'; Example = 'mode_check' },
    @{ Package = 'scancraft-driver-revopoint'; Example = 'live_scan' },
    @{ Package = 'scancraft-driver-revopoint'; Example = 'stream_probe' },
    @{ Package = 'scancraft-align'; Example = 'merge_ply' }
)
if (Test-Path (Join-Path $repo 'crates\scancraft-mesh\examples\solid_ply.rs')) {
    $tools += @{ Package = 'scancraft-mesh'; Example = 'solid_ply' }
}

if (-not $SkipBuild) {
    $env:CARGO_TARGET_DIR = $TargetDir
    $env:CARGO_INCREMENTAL = '0'
    # Static C runtime: the exe runs without the Visual C++ redistributable.
    $env:RUSTFLAGS = '-C target-feature=+crt-static'
    Push-Location $repo
    try {
        cargo build --release -p scancraft
        if ($LASTEXITCODE -ne 0) { throw 'cargo build of the app failed' }
        foreach ($t in $tools) {
            cargo build --release -p $t.Package --example $t.Example
            if ($LASTEXITCODE -ne 0) { throw "cargo build of $($t.Example) failed" }
        }
    } finally { Pop-Location }
}

$stage = Join-Path $Out $name
if (Test-Path $stage) { Remove-Item $stage -Recurse -Force }
New-Item -ItemType Directory -Force (Join-Path $stage 'tools') | Out-Null
Copy-Item (Join-Path $TargetDir 'release\scancraft.exe') $stage
foreach ($t in $tools) {
    Copy-Item (Join-Path $TargetDir "release\examples\$($t.Example).exe") (Join-Path $stage 'tools')
}
Copy-Item (Join-Path $here 'ScanCraft (record).bat') $stage
# Icons for the installer's extra shortcuts and the file types (the app icon is inside scancraft.exe).
New-Item -ItemType Directory -Force (Join-Path $stage 'icons') | Out-Null
foreach ($ico in 'scancraft-record', 'scancraft-mock', 'scancraft-project', 'scancraft-bundle') {
    Copy-Item (Join-Path $repo "packaging\icons\$ico.ico") (Join-Path $stage 'icons')
}
Copy-Item (Join-Path $repo 'apps\scancraft\ATTRIBUTION.md') $stage
Copy-Item (Join-Path $repo 'LICENSE-MIT'), (Join-Path $repo 'LICENSE-APACHE') $stage
((Get-Content (Join-Path $here 'README.txt') -Raw).Replace('@VERSION@', $version).Replace('@DATE@', $date) -replace "`r?`n", "`r`n") |
    Set-Content (Join-Path $stage 'README.txt') -Encoding utf8
Set-Content (Join-Path $stage 'VERSION.txt') "$version`n$date" -Encoding ascii

$zip = Join-Path $Out "$name.zip"
if (Test-Path $zip) { Remove-Item $zip -Force }
Compress-Archive -Path $stage -DestinationPath $zip -CompressionLevel Optimal

$setup = Join-Path $Out "ScanCraft-Setup-$version.exe"
if (Test-Path $setup) { Remove-Item $setup -Force }
$work = Join-Path $Out 'installer-work'
if (Test-Path $work) { Remove-Item $work -Recurse -Force }
New-Item -ItemType Directory -Force $work | Out-Null

if (-not $Iscc) {
    $Iscc = @(
        (Join-Path $env:LOCALAPPDATA 'Programs\Inno Setup 6\ISCC.exe'),
        (Join-Path ${env:ProgramFiles(x86)} 'Inno Setup 6\ISCC.exe'),
        (Join-Path $env:ProgramFiles 'Inno Setup 6\ISCC.exe')
    ) | Where-Object { $_ -and (Test-Path $_) } | Select-Object -First 1
    if (-not $Iscc) { $Iscc = (Get-Command ISCC.exe -ErrorAction SilentlyContinue).Source }
}

if ($Iscc) {
    # Inno Setup: the classic installer from the staged folder. One licence text for its page.
    Write-Host "Installer: Inno Setup ($Iscc)"
    $license = Join-Path $work 'LICENSE.txt'
    $licenseText = "ScanCraft is licensed under the MIT licence or the Apache License 2.0, at your option. " +
        "Both texts follow.`r`n`r`n" + (Get-Content (Join-Path $repo 'LICENSE-MIT') -Raw) +
        "`r`n`r`n" + ('=' * 72) + "`r`n`r`n" + (Get-Content (Join-Path $repo 'LICENSE-APACHE') -Raw)
    Set-Content $license $licenseText -Encoding utf8
    & $Iscc /Q "/DAppVersion=$version" "/DStageDir=$stage" "/DOutDir=$Out" "/DLicenseFile=$license" (Join-Path $here 'scancraft.iss')
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path $setup)) { throw "Inno Setup did not produce $setup (exit $LASTEXITCODE)" }
    Remove-Item $work -Recurse -Force
} else {
# Fallback without Inno Setup: IExpress packs payload.zip + install scripts into one
# self-extracting exe that runs install.cmd (per-user install, no options, no elevation).
Write-Warning 'Inno Setup (ISCC.exe) not found: building the old IExpress installer (per-user, no options) instead. Install Inno Setup 6 or pass -Iscc for the classic installer.'
Copy-Item $zip (Join-Path $work 'payload.zip')
Copy-Item (Join-Path $here 'install.ps1'), (Join-Path $here 'uninstall.ps1') $work
Set-Content (Join-Path $work 'install.cmd') "@echo off`r`npowershell.exe -NoProfile -ExecutionPolicy Bypass -File `"%~dp0install.ps1`"`r`n" -Encoding ascii

$files = 'payload.zip', 'install.ps1', 'uninstall.ps1', 'install.cmd'
$fileLines = ($files | ForEach-Object -Begin { $i = 0 } -Process { "FILE$i=`"$_`""; $i++ }) -join "`r`n"
$sourceLines = (0..($files.Count - 1) | ForEach-Object { "%FILE$_%=" }) -join "`r`n"
$sed = @"
[Version]
Class=IEXPRESS
SEDVersion=3
[Options]
PackagePurpose=InstallApp
ShowInstallProgramWindow=1
HideExtractAnimation=0
UseLongFileName=1
InsideCompressed=0
CAB_FixedSize=0
CAB_ResvCodeSigning=0
RebootMode=N
InstallPrompt=Install ScanCraft $version for the current user?
DisplayLicense=
FinishMessage=
TargetName=$setup
FriendlyName=ScanCraft $version Setup
AppLaunched=cmd.exe /c install.cmd
PostInstallCmd=<None>
AdminQuietInstCmd=
UserQuietInstCmd=
SourceFiles=SourceFiles
[SourceFiles]
SourceFiles0=$work\
[SourceFiles0]
$sourceLines
[Strings]
$fileLines
"@
$sedPath = Join-Path $work 'scancraft.sed'
Set-Content $sedPath ($sed -replace "`r?`n", "`r`n") -Encoding ascii
$p = Start-Process "$env:SystemRoot\System32\iexpress.exe" -ArgumentList '/N', '/Q', $sedPath -Wait -PassThru
if (-not (Test-Path $setup)) { throw "IExpress did not produce $setup (exit $($p.ExitCode)); see $sedPath" }
Remove-Item $work -Recurse -Force
}

foreach ($f in $zip, $setup) {
    $h = (Get-FileHash $f -Algorithm SHA256).Hash
    Write-Host ("{0}  {1:N1} MB  SHA-256 {2}" -f (Split-Path $f -Leaf), ((Get-Item $f).Length / 1MB), $h)
}
