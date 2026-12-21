# build + flash + show filtered log: powershell -File tools\flash_log.ps1 [seconds] [regex]
param([int]$Sec = 20, [string]$Pat = "uvc|HUB|render|E \(|W \(|Guru|assert|abort|USB|frame|gui|main")
Set-Location (Split-Path $PSScriptRoot -Parent)
. .\idf-env.ps1
$out = python "$Env:IDF_PATH\tools\idf.py" --preview -p COM59 flash 2>&1
if ($LASTEXITCODE -ne 0) { Write-Host "BUILD/FLASH FAILED"; $out | Select-Object -Last 25; exit 1 }
Write-Host "FLASH OK"
$env:PYTHONIOENCODING = 'utf-8'
python tools\log.py $Sec | Select-String -Pattern $Pat
