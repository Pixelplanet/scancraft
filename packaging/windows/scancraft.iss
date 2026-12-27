; ScanCraft installer (Inno Setup 6). Compiled by build_release.ps1:
;
;   ISCC.exe /DAppVersion=0.3.0 /DStageDir=<staged release folder> /DOutDir=<output folder>
;            /DLicenseFile=<combined licence text> packaging\windows\scancraft.iss
;
; Per-user install by default (no administrator rights, %LOCALAPPDATA%\Programs\ScanCraft); the
; wizard also offers an install for all users (Program Files, needs administrator rights).
; Silent install for the current user:
;   ScanCraft-Setup-<version>.exe /VERYSILENT /SUPPRESSMSGBOXES /CURRENTUSER [/DIR=<folder>]
;       [/TASKS="desktopicon,assoc,aidownload"] [/LOG=<file>]
; The task "aidownload" asks the app to download the AI object-segmentation models on its first
; start (about 600 MB, unchecked by default). Setup itself downloads nothing.
; The uninstaller removes the program, its shortcuts and file types and keeps user data: projects,
; recordings (%LOCALAPPDATA%\ScanCraft\recordings) and settings (%LOCALAPPDATA%\ScanCraft).

#ifndef AppVersion
  #define AppVersion "0.0.0"
#endif
#ifndef StageDir
  #error StageDir (the staged release folder) is not defined; build with build_release.ps1
#endif
#ifndef OutDir
  #define OutDir SourcePath + "\..\..\target\dist"
#endif
#ifndef LicenseFile
  #define LicenseFile StageDir + "\LICENSE-MIT"
#endif

[Setup]
; Never change the AppId: Windows and later setups find the installation by it.
AppId={{8E93F3BA-9825-421A-999D-D4720BAAE22B}
AppName=ScanCraft
AppVersion={#AppVersion}
AppVerName=ScanCraft {#AppVersion}
AppPublisher=ScanCraft contributors
AppPublisherURL=https://github.com/Pixelplanet/scancraft
AppSupportURL=https://github.com/Pixelplanet/scancraft/issues
AppUpdatesURL=https://github.com/Pixelplanet/scancraft/releases
VersionInfoVersion={#AppVersion}
VersionInfoProductName=ScanCraft
VersionInfoDescription=ScanCraft Setup
; {autopf}: %LOCALAPPDATA%\Programs for the current user, Program Files for all users.
DefaultDirName={autopf}\ScanCraft
DefaultGroupName=ScanCraft
AllowNoIcons=yes
DisableWelcomePage=no
DisableDirPage=no
DisableProgramGroupPage=no
LicenseFile={#LicenseFile}
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog commandline
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
ChangesAssociations=yes
; The Windows Restart Manager asks a running ScanCraft to close before the files are replaced
; (WM_QUERYENDSESSION with ENDSESSION_CLOSEAPP, then WM_CLOSE); the app answers it (session_close
; in apps/scancraft): a project with nothing unsaved closes, a capture is stopped through its
; normal stop first, and unsaved changes bring the normal Save / Discard / Cancel question, which
; leaves Setup reporting the app as still running until the user has decided.
; No AppMutex on purpose: it would stop Setup before the Restart Manager can ask the app to
; close, and a silent setup (/VERYSILENT) would abort instead of closing ScanCraft.
; The default CloseApplicationsFilter covers the .exe and .dll files Setup replaces.
CloseApplications=yes
; A log of every run in %TEMP% ("Setup Log <date> #<n>.txt"), so a failed or odd install can be
; looked at afterwards (/LOG=<file> picks another place).
SetupLogging=yes
; Do not silently start ScanCraft again after an update: only one program may use the scanner,
; and the user starts it when ready.
RestartApplications=no
SetupIconFile={#SourcePath}\..\icons\scancraft-setup.ico
UninstallDisplayIcon={app}\scancraft.exe
UninstallDisplayName=ScanCraft
OutputDir={#OutDir}
OutputBaseFilename=ScanCraft-Setup-{#AppVersion}
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Messages]
FinishedLabel=Setup has installed [name] on your computer.%n%nClose Revo Scan before connecting to a scanner: only one program can use it at a time.%n%nClick Finish to exit Setup.

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked
Name: "assoc"; Description: "Open .scancraft projects and .scancraftz bundles with ScanCraft"; GroupDescription: "File types:"
; Nothing is downloaded by Setup itself: it leaves a marker file and the app runs its own verified
; download on its next start (see WriteAiDownloadRequest below).
Name: "aidownload"; Description: "Download the AI models (about 600 MB) on first start"; GroupDescription: "AI Object: click the object in a colour picture to keep only it, in Clean or while scanning. The models run on this PC; your scans and images are not uploaded. Uses Microsoft DirectML, which has its own licence and diagnostics notice."; Flags: unchecked

[Files]
Source: "{#StageDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[Icons]
Name: "{group}\ScanCraft"; Filename: "{app}\scancraft.exe"; Comment: "Open 3D scanner software"
Name: "{group}\ScanCraft (simulated scanner)"; Filename: "{app}\scancraft.exe"; Parameters: "--mock"; IconFilename: "{app}\icons\scancraft-mock.ico"; Comment: "ScanCraft with a built-in simulated scanner"
Name: "{group}\ScanCraft (record raw streams)"; Filename: "{app}\ScanCraft (record).bat"; IconFilename: "{app}\icons\scancraft-record.ico"; Comment: "ScanCraft, also saving the raw stream of every scan to %LOCALAPPDATA%\ScanCraft\recordings"
Name: "{group}\{cm:UninstallProgram,ScanCraft}"; Filename: "{uninstallexe}"
Name: "{autodesktop}\ScanCraft"; Filename: "{app}\scancraft.exe"; Comment: "Open 3D scanner software"; Tasks: desktopicon

[Registry]
; File types: HKA is HKCU\Software\Classes for the current user, HKLM for all users. The
; uninstaller removes the ProgIDs and the extension values that point at them.
Root: HKA; Subkey: "Software\Classes\.scancraft"; ValueType: string; ValueName: ""; ValueData: "ScanCraft.Project"; Flags: uninsdeletevalue uninsdeletekeyifempty; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\.scancraft\OpenWithProgids"; ValueType: string; ValueName: "ScanCraft.Project"; ValueData: ""; Flags: uninsdeletevalue uninsdeletekeyifempty; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ScanCraft.Project"; ValueType: string; ValueName: ""; ValueData: "ScanCraft project"; Flags: uninsdeletekey; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ScanCraft.Project"; ValueType: string; ValueName: "FriendlyTypeName"; ValueData: "ScanCraft project"; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ScanCraft.Project\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: """{app}\icons\scancraft-project.ico"",0"; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ScanCraft.Project\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\scancraft.exe"" ""%1"""; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\.scancraftz"; ValueType: string; ValueName: ""; ValueData: "ScanCraft.Bundle"; Flags: uninsdeletevalue uninsdeletekeyifempty; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\.scancraftz\OpenWithProgids"; ValueType: string; ValueName: "ScanCraft.Bundle"; ValueData: ""; Flags: uninsdeletevalue uninsdeletekeyifempty; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ScanCraft.Bundle"; ValueType: string; ValueName: ""; ValueData: "ScanCraft project bundle"; Flags: uninsdeletekey; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ScanCraft.Bundle"; ValueType: string; ValueName: "FriendlyTypeName"; ValueData: "ScanCraft project bundle"; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ScanCraft.Bundle\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: """{app}\icons\scancraft-bundle.ico"",0"; Tasks: assoc
Root: HKA; Subkey: "Software\Classes\ScanCraft.Bundle\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\scancraft.exe"" ""%1"""; Tasks: assoc

[Run]
; For the current user Setup runs without elevation and starts ScanCraft itself. For all users
; Setup runs elevated, and a postinstall entry normally starts the program as the user who
; started Setup through Inno's spawn server (the first, non-elevated Setup process). On
; 2026-12-09 that process was gone by the end of an all-users install ("Internal error:
; CallSpawnServer: Unexpected response: $0" on the last page, cause unknown; its earlier calls
; in PrepareToInstall worked). Explorer, started from the elevated Setup, hands the program to the
; desktop's shell, so ScanCraft runs as the signed-in user, not as administrator, without the
; spawn server.
Filename: "{app}\scancraft.exe"; Description: "Start ScanCraft"; Flags: nowait postinstall skipifsilent; Check: not IsAdminInstallMode
Filename: "{win}\explorer.exe"; Parameters: """{app}\scancraft.exe"""; Description: "Start ScanCraft"; Flags: nowait postinstall skipifsilent runascurrentuser; Check: IsAdminInstallMode

[Code]
const
  // The per-user install of the 0.3.0 setup (IExpress + install.ps1).
  OldKey = 'Software\Microsoft\Windows\CurrentVersion\Uninstall\ScanCraft';
  // This setup's own Apps entry (AppId + '_is1'), in HKCU or HKLM.
  InnoKey = 'Software\Microsoft\Windows\CurrentVersion\Uninstall\{8E93F3BA-9825-421A-999D-D4720BAAE22B}_is1';

var
  OldDir: String;

// The folder of an install made by the old setup, or '' when there is none.
function FindOldInstall(): String;
var
  Loc: String;
begin
  Result := '';
  if RegQueryStringValue(HKCU, OldKey, 'InstallLocation', Loc) and FileExists(AddBackslash(Loc) + 'uninstall.ps1') then
    Result := RemoveBackslashUnlessRoot(Loc)
  else begin
    Loc := ExpandConstant('{localappdata}\Programs\ScanCraft');
    if FileExists(Loc + '\uninstall.ps1') then
      Result := Loc;
  end;
end;

// Removes an old-setup install whose scancraft.exe is gone (deleted by hand, quarantined): its
// uninstall.ps1 refuses to run then, so its Apps entry would stay for good. Does what that
// script does, without asking: shortcuts, file types, Apps entry and program files; the
// recordings folder and %LOCALAPPDATA%\ScanCraft are kept.
procedure RemoveBrokenOldInstall();
var
  Find: TFindRec;
  Path, Value: String;
begin
  DelTree(ExpandConstant('{userprograms}\ScanCraft'), True, True, True);
  DeleteFile(ExpandConstant('{userdesktop}\ScanCraft.lnk'));
  RegDeleteKeyIncludingSubkeys(HKCU, 'Software\Classes\ScanCraft.Project');
  RegDeleteKeyIncludingSubkeys(HKCU, 'Software\Classes\ScanCraft.Bundle');
  if RegQueryStringValue(HKCU, 'Software\Classes\.scancraft', '', Value) and (Value = 'ScanCraft.Project') then
    RegDeleteKeyIncludingSubkeys(HKCU, 'Software\Classes\.scancraft');
  if RegQueryStringValue(HKCU, 'Software\Classes\.scancraftz', '', Value) and (Value = 'ScanCraft.Bundle') then
    RegDeleteKeyIncludingSubkeys(HKCU, 'Software\Classes\.scancraftz');
  RegDeleteKeyIncludingSubkeys(HKCU, OldKey);
  if FindFirst(OldDir + '\*', Find) then begin
    try
      repeat
        Path := OldDir + '\' + Find.Name;
        if (Find.Name = '.') or (Find.Name = '..') or (CompareText(Find.Name, 'recordings') = 0) then
          continue;
        if Find.Attributes and FILE_ATTRIBUTE_DIRECTORY <> 0 then
          DelTree(Path, True, True, True)
        else
          DeleteFile(Path);
      until not FindNext(Find);
    finally
      FindClose(Find);
    end;
  end;
  RemoveDir(OldDir);
end;

// True when the user who started Setup has this HKCU key. After elevating with another
// account's credentials, HKCU and {localappdata} here belong to that administrator account.
function OriginalUserHasKey(const Key: String): Boolean;
var
  Code: Integer;
begin
  Result := ExecAsOriginalUser(ExpandConstant('{sys}\reg.exe'), 'query "HKCU\' + Key + '"', '',
    SW_HIDE, ewWaitUntilTerminated, Code) and (Code = 0);
end;

// True when the user who started Setup still has a folder made by the old setup.
function OriginalUserHasOldFolder(): Boolean;
var
  Code: Integer;
begin
  Result := ExecAsOriginalUser(ExpandConstant('{cmd}'),
    '/c if exist "%LOCALAPPDATA%\Programs\ScanCraft\uninstall.ps1" (exit 0) else (exit 1)', '',
    SW_HIDE, ewWaitUntilTerminated, Code) and (Code = 0);
end;

function InitializeSetup(): Boolean;
begin
  OldDir := FindOldInstall();
  if OldDir <> '' then
    Log('Found an install of the old ScanCraft setup in ' + OldDir);
  Result := True;
end;

function UpdateReadyMemo(Space, NewLine, MemoUserInfoInfo, MemoDirInfo, MemoTypeInfo, MemoComponentsInfo, MemoGroupInfo, MemoTasksInfo: String): String;
begin
  Result := '';
  if OldDir <> '' then
    Result := 'Earlier ScanCraft installation (removed first, its recordings folder is kept):' + NewLine + Space + OldDir + NewLine + NewLine;
  Result := Result + MemoDirInfo + NewLine + NewLine;
  if MemoGroupInfo <> '' then
    Result := Result + MemoGroupInfo + NewLine + NewLine;
  if MemoTasksInfo <> '' then
    Result := Result + MemoTasksInfo + NewLine;
end;

// The "Download the AI models (about 600 MB) on first start" task. Setup downloads nothing: it
// leaves an empty marker file (ai-download-requested) and the app answers it on its next start by
// running its own SHA-256 verified download, with the licence notices on screen. The checkbox is
// the consent; its description names the Microsoft DirectML component's own licence and
// diagnostics notice, so the task does not promise that nothing is sent.
//  - "Install for me only": the marker goes to this user's %LOCALAPPDATA%\ScanCraft.
//  - "Install for all users": the marker goes to %PROGRAMDATA%\ScanCraft, so the first start of
//    any user takes it and that user gets the models in their own %LOCALAPPDATA%; the AI models
//    are per user. That folder is opened to plain users so the app can take the marker away.
procedure WriteAiDownloadRequest();
var
  Dir, Marker: String;
  Code: Integer;
begin
  if IsAdminInstallMode() then
    Dir := ExpandConstant('{commonappdata}\ScanCraft')
  else
    Dir := ExpandConstant('{localappdata}\ScanCraft');
  ForceDirectories(Dir);
  Marker := Dir + '\ai-download-requested';
  if FileExists(Marker) then begin
    Log('AI model download already requested: ' + Marker);
    exit;
  end;
  if not SaveStringToFile(Marker, 'ScanCraft: download the AI models (about 600 MB) on first start.' + #13#10, False) then begin
    Log('Could not write the AI model download request: ' + Marker);
    exit;
  end;
  Log('AI model download requested on first start: ' + Marker);
  if IsAdminInstallMode() then
    // The app runs as a plain user, who must be able to take the request away again.
    Exec(ExpandConstant('{sys}\icacls.exe'), '"' + Dir + '" /grant *S-1-5-32-545:(OI)(CI)M', '',
      SW_HIDE, ewWaitUntilTerminated, Code);
end;

procedure CurStepChanged(CurStep: TSetupStep);
begin
  if (CurStep = ssPostInstall) and WizardIsTaskSelected('aidownload') then
    WriteAiDownloadRequest();
end;

// Removes the old setup's install (its own uninstall.ps1, quietly: recordings and
// %LOCALAPPDATA%\ScanCraft are kept), so there are never two installs or two Apps entries.
function PrepareToInstall(var NeedsRestart: Boolean): String;
var
  Code, I: Integer;
  Uninstall: String;
begin
  Result := '';
  if OldDir <> '' then begin
    Uninstall := OldDir + '\uninstall.ps1';
    if not FileExists(OldDir + '\scancraft.exe') then begin
      Log('The old ScanCraft install has no scancraft.exe; removing what is left of it: ' + OldDir);
      RemoveBrokenOldInstall();
    end else begin
      Log('Removing the old ScanCraft install: ' + Uninstall);
      if not Exec(ExpandConstant('{sys}\WindowsPowerShell\v1.0\powershell.exe'),
          '-NoProfile -ExecutionPolicy Bypass -File "' + Uninstall + '" -Quiet',
          ExpandConstant('{tmp}'), SW_HIDE, ewWaitUntilTerminated, Code) then
        Code := -1;
      Log('Old uninstaller exit code: ' + IntToStr(Code));
      // It deletes itself (and the folder, if empty) a moment after it ends.
      I := 0;
      while FileExists(Uninstall) and (I < 40) do begin
        Sleep(250);
        I := I + 1;
      end;
      Sleep(1000);
    end;
    if FileExists(OldDir + '\scancraft.exe') or RegKeyExists(HKCU, OldKey) then begin
      Result := 'The earlier ScanCraft installation in ' + OldDir + ' could not be removed. ' +
        'Close ScanCraft (stop any scan first) and run Setup again, or remove ScanCraft under Settings > Apps first.';
      exit;
    end;
    Log('Old ScanCraft install removed');
  end;
  // This setup for the other kind of user: one installation only. All users (administrator):
  // the current user's own installation is removed first. Current user: an installation for
  // all users needs an administrator to remove it, so Setup stops and says so.
  if IsAdminInstallMode() then begin
    if RegQueryStringValue(HKCU, InnoKey, 'QuietUninstallString', Uninstall)
        or RegQueryStringValue(HKCU, InnoKey, 'UninstallString', Uninstall) then begin
      Log('Removing the per-user ScanCraft installation first: ' + Uninstall);
      Exec(ExpandConstant('{cmd}'), '/c "' + Uninstall + ' /VERYSILENT /SUPPRESSMSGBOXES /NORESTART"',
        ExpandConstant('{tmp}'), SW_HIDE, ewWaitUntilTerminated, Code);
      // The uninstaller hands over to a copy of itself and returns at once: wait for it.
      I := 0;
      while RegKeyExists(HKCU, InnoKey) and (I < 120) do begin
        Sleep(250);
        I := I + 1;
      end;
      if RegKeyExists(HKCU, InnoKey) then begin
        Result := 'ScanCraft is also installed for your user only. Remove it under Settings > Apps first, then run Setup again.';
        exit;
      end;
    end;
  end else if RegKeyExists(HKLM, InnoKey) then begin
    Result := 'ScanCraft is installed for all users on this computer. Run Setup again and choose "Install for all users", ' +
      'or remove that installation under Settings > Apps first (needs administrator rights).';
    exit;
  end;
  // An old Apps entry whose folder is gone: remove the entry only.
  if RegQueryStringValue(HKCU, OldKey, 'UninstallString', Uninstall) and (Pos('uninstall.ps1', Lowercase(Uninstall)) > 0)
      and (FindOldInstall() = '') then begin
    Log('Removing the stale Apps entry of the old ScanCraft setup');
    RegDeleteKeyIncludingSubkeys(HKCU, OldKey);
  end;
  // All users, elevated with another account's credentials: the checks above saw that account's
  // HKCU. An installation of the user who started Setup cannot be removed from here.
  if IsAdminInstallMode() and (OriginalUserHasKey(InnoKey) or OriginalUserHasKey(OldKey) or OriginalUserHasOldFolder()) then begin
    Log('The user who started Setup has a per-user ScanCraft installation');
    Result := 'ScanCraft is installed for the user who started Setup (for that user only). Run Setup again and choose ' +
      '"Install for me only" to update that installation, or remove it under Settings > Apps first, signed in as that user.';
    exit;
  end;
end;
