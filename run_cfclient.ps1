# Launch Crazyflie Client (cfclient) for ESP-Drone from the isolated Python 3.12 venv
$cfclientExe = Join-Path $PSScriptRoot ".venv-cfclient\Scripts\cfclient.exe"
if (-not (Test-Path $cfclientExe)) {
    Write-Error "cfclient.exe not found at $cfclientExe"
    exit 1
}
& $cfclientExe @args
