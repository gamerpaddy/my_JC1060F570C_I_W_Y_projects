# build + flash lanspeed: powershell -File tools_flash.ps1 [port]
param([string]$Port = "COM59")
Set-Location $PSScriptRoot
. ..\thermalview\idf-env.ps1
& "$Env:IDF_PYTHON_ENV_PATH\Scripts\python.exe" "$Env:IDF_PATH\tools\idf.py" --preview -p $Port flash 2>&1 | Select-Object -Last 30
if ($LASTEXITCODE -ne 0) { Write-Host "BUILD/FLASH FAILED"; exit 1 }
Write-Host "FLASH OK"
