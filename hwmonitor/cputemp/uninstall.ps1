# Removes the temperature reader and PawnIO. Run as administrator.
if (Get-ScheduledTask -TaskName HwmonCpu -ErrorAction SilentlyContinue) {
    Stop-ScheduledTask -TaskName HwmonCpu
    Unregister-ScheduledTask -TaskName HwmonCpu -Confirm:$false
    Start-Sleep 1
}
Remove-Item "$env:ProgramFiles\HwmonCpu" -Recurse -Force -ErrorAction SilentlyContinue
Start-Process "$PSScriptRoot\download\PawnIO_setup.exe" -ArgumentList '-uninstall', '-silent' -Wait
'removed'
