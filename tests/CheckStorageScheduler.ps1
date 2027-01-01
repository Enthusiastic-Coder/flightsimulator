# Opt-in host test. Never install, enable or disable a task.
param([string]$Simulator)
$ErrorActionPreference = 'Stop'
$tools = Join-Path (Split-Path $PSScriptRoot) 'tools'
function Assert-FlightStorageDisabled([string]$Step) {
    # Status validates the description, executable, arguments and working directory.
    $task = & "$tools\CalibrationAutoSync.ps1" Status
    $sid = [Security.Principal.WindowsIdentity]::GetCurrent().User.Value
    if ($task.Path -ne "\FlightSimulator Calibration Sync $sid" -or
        $task.Enabled -ne $false -or $task.State -ne 1) {
        throw "Unexpected scheduled task at $Step"
    }
    Write-Output "$Step passed. Registered and disabled."
}
Assert-FlightStorageDisabled 'Identity'
foreach ($command in @('status','preflight')) {
    $options = if ($command -eq 'preflight') { '--dry-run' }
    & "$tools\Storage.cmd" $command $options | Out-Null
    if ($LASTEXITCODE) { throw "$command failed" }
    Assert-FlightStorageDisabled $command
}
if ($Simulator) {
    $exe = (Resolve-Path -LiteralPath $Simulator).Path
    $old = $env:FLIGHTSIM_OFFLINE
    try {
        $env:FLIGHTSIM_OFFLINE = '1'
        $app = Start-Process -FilePath $exe -WorkingDirectory (Split-Path $exe) -WindowStyle Hidden -PassThru
        if ($app.WaitForExit(9000)) { throw 'Simulator exited early' }
        $app.Refresh()
        if (!$app.Responding -or !$app.MainWindowHandle.ToInt64()) { throw 'No responsive main window' }
        Write-Output $app.MainWindowTitle
        Assert-FlightStorageDisabled 'Startup'
    } finally {
        $env:FLIGHTSIM_OFFLINE = $old
        if ($app -and !$app.HasExited) {
            if (!$app.CloseMainWindow() -or !$app.WaitForExit(15000)) { throw 'Simulator still open' }
        }
    }
    Assert-FlightStorageDisabled 'Shutdown'
}
