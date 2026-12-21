# Builds hwmoncpu.exe with the Visual Studio C++ tools and unpacks the PawnIO Intel module. Changes nothing on the system.
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$vcvars = Get-ChildItem 'C:\Program Files\Microsoft Visual Studio\*\*\VC\Auxiliary\Build\vcvars64.bat' |
    Sort-Object LastWriteTime | Select-Object -Last 1
if (-not $vcvars) { throw 'Visual Studio C++ tools not found' }
New-Item -ItemType Directory -Force out | Out-Null

cmd /c "`"$($vcvars.FullName)`" >nul && cl /nologo /W4 /WX /O2 /MT /D_CRT_SECURE_NO_WARNINGS /Foout\ /Feout\hwmoncpu.exe hwmoncpu.c advapi32.lib /link /DEPENDENTLOADFLAG:0x800"
if ($LASTEXITCODE) { throw 'build failed' }

Add-Type -AssemblyName System.IO.Compression.FileSystem
$zip = [IO.Compression.ZipFile]::OpenRead("$PSScriptRoot\download\release_0_2_12.zip")
[IO.Compression.ZipFileExtensions]::ExtractToFile($zip.GetEntry('IntelMSR.bin'), "$PSScriptRoot\out\IntelMSR.bin", $true)
$zip.Dispose()
"built $PSScriptRoot\out"
