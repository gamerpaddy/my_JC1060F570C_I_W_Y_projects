# Build this project, or build and flash it. Needs ESP-IDF v6.1.
#   .\build.ps1          build
#   .\build.ps1 COM5     build and flash
param([string]$Port)
Set-Location $PSScriptRoot
Remove-Item Env:MSYSTEM -ErrorAction SilentlyContinue      # ESP-IDF refuses to run when started from Git Bash

if (-not (Get-Command idf.py -ErrorAction SilentlyContinue)) {
    if (-not $env:IDF_PATH) { $env:IDF_PATH = 'C:\esp\v6.1\esp-idf' }
    if (-not $env:IDF_TOOLS_PATH -and (Test-Path 'C:\Espressif\tools')) { $env:IDF_TOOLS_PATH = 'C:\Espressif\tools' }
    if (-not (Test-Path "$env:IDF_PATH\export.ps1")) {
        Write-Host 'ESP-IDF v6.1 not found. Set IDF_PATH, or run this from an ESP-IDF PowerShell.'
        exit 1
    }
    . "$env:IDF_PATH\export.ps1"
}

$action = @('build')
if ($Port) { $action = @('-p', $Port, 'flash') }
python "$env:IDF_PATH\tools\idf.py" --preview @action      # esp32s31 is a preview target in v6.1
exit $LASTEXITCODE
