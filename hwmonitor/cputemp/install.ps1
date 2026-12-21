# Installs PawnIO and the temperature reader. Run as administrator, after build.ps1. No restart, no boot settings.
#   download\PawnIO_setup.exe     the official signed installer (https://pawnio.eu)
#   %ProgramFiles%\HwmonCpu       hwmoncpu.exe + IntelMSR.bin, started by the scheduled task "HwmonCpu" (SYSTEM)
$ErrorActionPreference = 'Stop'
$log = "$PSScriptRoot\install.log"
Start-Transcript $log -Force | Out-Null
try {
    $admin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
    if (-not $admin) { throw 'not running as administrator' }

    $setup = "$PSScriptRoot\download\PawnIO_setup.exe"
    $sig = Get-AuthenticodeSignature $setup
    if ($sig.Status -ne 'Valid' -or $sig.SignerCertificate.Subject -notmatch 'O=namazso') { throw "bad signature on $setup" }
    if (-not (Test-Path "$env:ProgramFiles\PawnIO\PawnIOLib.dll")) {
        $p = Start-Process $setup -ArgumentList '-install', '-silent' -Wait -PassThru
        "PawnIO setup exit code: $($p.ExitCode)"
    }
    if (-not (Test-Path "$env:ProgramFiles\PawnIO\PawnIOLib.dll")) { throw 'PawnIO did not install' }

    $dst = "$env:ProgramFiles\HwmonCpu"
    if (Get-ScheduledTask -TaskName HwmonCpu -ErrorAction SilentlyContinue) {
        Stop-ScheduledTask -TaskName HwmonCpu
        Start-Sleep 1
    }
    New-Item -ItemType Directory -Force $dst | Out-Null
    Copy-Item "$PSScriptRoot\out\hwmoncpu.exe", "$PSScriptRoot\out\IntelMSR.bin" $dst -Force

    $action = New-ScheduledTaskAction -Execute "$dst\hwmoncpu.exe"
    $triggers = (New-ScheduledTaskTrigger -AtStartup), (New-ScheduledTaskTrigger -AtLogOn)
    $who = New-ScheduledTaskPrincipal -UserId 'SYSTEM' -RunLevel Highest
    $settings = New-ScheduledTaskSettingsSet -ExecutionTimeLimit ([TimeSpan]::Zero) -AllowStartIfOnBatteries `
        -DontStopIfGoingOnBatteries -MultipleInstances IgnoreNew -RestartCount 3 -RestartInterval (New-TimeSpan -Minutes 1)
    Register-ScheduledTask -TaskName HwmonCpu -Action $action -Trigger $triggers -Principal $who -Settings $settings -Force | Out-Null
    Start-ScheduledTask -TaskName HwmonCpu
    Start-Sleep 3

    $info = Get-ScheduledTaskInfo -TaskName HwmonCpu
    "task state: $((Get-ScheduledTask -TaskName HwmonCpu).State), last result: $($info.LastTaskResult)"
    $map = [IO.MemoryMappedFiles.MemoryMappedFile]::OpenExisting('Global\HwmonCpu', 'Read')
    $view = $map.CreateViewAccessor(0, 24, 'Read')
    "CPU temperature: $($view.ReadSingle(8)) C, package power: $($view.ReadSingle(12)) W"
    $view.Dispose(); $map.Dispose()
    'OK'
} catch {
    "FAILED: $_"
} finally {
    Stop-Transcript | Out-Null
}
