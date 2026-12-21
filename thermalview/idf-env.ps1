# Dot-source this file:  . .\idf-env.ps1   -> sets up ESP-IDF v6.1 (esp32s31 preview target) in the current shell
$env:IDF_PATH = "C:\esp\v6.1\esp-idf"
$env:IDF_TOOLS_PATH = "C:\Espressif\tools"
$env:IDF_PYTHON_ENV_PATH = "C:\Espressif\tools\python_env\idf6.1_py3.11_env"
$py = "$env:IDF_PYTHON_ENV_PATH\Scripts\python.exe"
$exp = & $py "$env:IDF_PATH\tools\idf_tools.py" export --format key-value 2>$null
foreach ($l in $exp) {
  if ($l -match '^([^=]+)=(.*)$') {
    $k = $Matches[1]; $v = $Matches[2]
    if ($k -eq 'PATH') { $v = $v.Replace('%PATH%', $env:PATH) }
    Set-Item -Path "env:$k" -Value $v
  }
}
