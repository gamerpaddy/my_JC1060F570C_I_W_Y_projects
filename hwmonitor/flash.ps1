# build + flash: powershell -File flash.ps1 [port]      (build only: powershell -File flash.ps1 none)
param([string]$Port = "COM59")
Set-Location $PSScriptRoot
Remove-Item Env:MSYSTEM -ErrorAction SilentlyContinue      # ESP-IDF refuses to run when started from Git Bash
. ..\thermalview\idf-env.ps1
$action = if ($Port -eq "none") { @("build") } else { @("-p", $Port, "flash") }
$done = $false
& "$Env:IDF_PYTHON_ENV_PATH\Scripts\python.exe" "$Env:IDF_PATH\tools\idf.py" --preview @action 2>&1 | ForEach-Object {
    "$_"
    if ("$_" -match "Project build complete|Hard resetting|^Done$") { $done = $true }
}
if ($LASTEXITCODE -ne 0 -or -not $done) { Write-Host "BUILD/FLASH FAILED"; exit 1 }
Write-Host "OK"
