; SkyScatter for FSX - Inno Setup script
; Build: ISCC.exe /DMyVersion=0.1.0 installer.iss   (output in dist\)

#ifndef MyVersion
  #define MyVersion "0.11.3"
#endif

[Setup]
AppId={{B7A3C2E4-5D1F-4E8A-9C36-2F7D8A1B4E90}
AppName=SkyScatter for FSX
AppVersion={#MyVersion}
AppPublisher=SkyScatter
DefaultDirName={localappdata}\SkyScatter
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
OutputDir=dist
OutputBaseFilename=SkyScatter-Setup-{#MyVersion}
Compression=lzma2
SolidCompression=yes
WizardStyle=modern
InfoBeforeFile=installer-info.txt
UninstallDisplayName=SkyScatter for FSX

[Files]
Source: "skyscatter.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "skyscatter.ini"; DestDir: "{app}"; Flags: onlyifdoesntexist uninsneveruninstall
Source: "cloudnoise.bin"; DestDir: "{app}"; Flags: ignoreversion
Source: "README.md"; DestDir: "{app}"; Flags: ignoreversion

[UninstallDelete]
Type: files; Name: "{app}\skyscatter.log"
Type: dirifempty; Name: "{app}"

[Code]
const
  CRLF = #13#10;
  EndTag = '</Launch.Addon>';

function DllXmlPath: string;
begin
  Result := ExpandConstant('{userappdata}\Microsoft\Flight Simulator X\DLL.XML');
end;

function AddonBlock: string;
begin
  Result :=
    '  <Launch.Addon>' + CRLF +
    '    <Name>SkyScatter</Name>' + CRLF +
    '    <Disabled>False</Disabled>' + CRLF +
    '    <ManualLoad>False</ManualLoad>' + CRLF +
    '    <Path>' + ExpandConstant('{app}\skyscatter.dll') + '</Path>' + CRLF +
    '  </Launch.Addon>' + CRLF;
end;

function FreshDllXml: string;
begin
  Result :=
    '<?xml version="1.0" encoding="Windows-1252"?>' + CRLF +
    '<SimBase.Document Type="Launch" version="1,0">' + CRLF +
    '  <Descr>Launch</Descr>' + CRLF +
    '  <Filename>dll.xml</Filename>' + CRLF +
    '  <Disabled>False</Disabled>' + CRLF +
    '  <Launch.ManualLoad>False</Launch.ManualLoad>' + CRLF +
    AddonBlock +
    '</SimBase.Document>' + CRLF;
end;

function LastPosBefore(const Sub, S: string; Limit: Integer): Integer;
var
  i: Integer;
begin
  Result := 0;
  for i := Limit - 1 downto 1 do
    if Copy(S, i, Length(Sub)) = Sub then
    begin
      Result := i;
      Exit;
    end;
end;

{ Removes every <Launch.Addon> block whose <Name> is SkyScatter. }
procedure RemoveAddon(var S: string);
var
  p, a, b: Integer;
begin
  p := Pos('<Name>SkyScatter</Name>', S);
  while p > 0 do
  begin
    a := LastPosBefore('<Launch.Addon>', S, p);
    b := Pos(EndTag, Copy(S, p, Length(S)));
    if (a = 0) or (b = 0) then Break;
    b := p + b - 1 + Length(EndTag);
    while (a > 1) and ((S[a - 1] = ' ') or (S[a - 1] = #9)) do a := a - 1;
    while (b <= Length(S)) and ((S[b] = #13) or (S[b] = #10)) do b := b + 1;
    Delete(S, a, b - a);
    p := Pos('<Name>SkyScatter</Name>', S);
  end;
end;

procedure RegisterAddon;
var
  raw: AnsiString;
  S: string;
  p: Integer;
begin
  ForceDirectories(ExtractFilePath(DllXmlPath));
  if FileExists(DllXmlPath) then
  begin
    FileCopy(DllXmlPath, DllXmlPath + '.skyscatter.bak', True);
    if LoadStringFromFile(DllXmlPath, raw) then S := String(raw) else S := '';
    RemoveAddon(S);
    p := Pos('</SimBase.Document>', S);
    if p > 0 then
      Insert(AddonBlock, S, p)
    else
      S := FreshDllXml;
  end
  else
    S := FreshDllXml;
  SaveStringToFile(DllXmlPath, AnsiString(S), False);
end;

procedure UnregisterAddon;
var
  raw: AnsiString;
  S: string;
begin
  if not FileExists(DllXmlPath) then Exit;
  if not LoadStringFromFile(DllXmlPath, raw) then Exit;
  S := String(raw);
  RemoveAddon(S);
  SaveStringToFile(DllXmlPath, AnsiString(S), False);
end;

procedure CurStepChanged(CurStep: TSetupStep);
begin
  if CurStep = ssPostInstall then RegisterAddon;
end;

procedure CurUninstallStepChanged(CurUninstallStep: TUninstallStep);
begin
  if CurUninstallStep = usUninstall then UnregisterAddon;
end;
