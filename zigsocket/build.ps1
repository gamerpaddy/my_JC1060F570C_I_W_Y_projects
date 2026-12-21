# usage: .\build.ps1 [flash]   (run from this folder)
. "$PSScriptRoot\idf-env.ps1"
Set-Location $PSScriptRoot
if ($args[0] -eq 'flash') { python "$env:IDF_PATH\tools\idf.py" --preview -p COM59 flash } else { python "$env:IDF_PATH\tools\idf.py" --preview build }
