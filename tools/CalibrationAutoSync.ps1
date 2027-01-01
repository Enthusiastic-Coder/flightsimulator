param([ValidateSet('Enable','Disable','Status','Preview')][string]$Action = 'Status')
$ErrorActionPreference = 'Stop'
$identity = [Security.Principal.WindowsIdentity]::GetCurrent()
$name = "FlightSimulator Calibration Sync $($identity.User.Value)"
$description = 'FlightSimulator verified offline evidence upload v1'
$python = (& python -E -s -c 'import sys;print(sys.executable)').Trim()
$work = Split-Path -Parent $PSScriptRoot
$arguments = '-E -s -B "' + (Join-Path $PSScriptRoot 'storage.py') + '" auto'
if ($Action -eq 'Preview') {
    Write-Output "$name | $work | $python $arguments"
    return
}
$service = New-Object -ComObject Schedule.Service
$service.Connect()
$root = $service.GetFolder('\')
$existing = $root.GetTasks(1) | Where-Object { $_.Name -eq $name }
if ($existing) {
    $spec = $existing.Definition
    if ($spec.RegistrationInfo.Description -ne $description -or $spec.Actions.Count -ne 1 -or
        $spec.Actions.Item(1).Arguments -ne $arguments -or $spec.Actions.Item(1).Path -ne $python -or
        $spec.Actions.Item(1).WorkingDirectory -ne $work) { throw 'Unexpected task definition. Inspect in Task Scheduler.' }
    if ($Action -in 'Enable','Disable') {
        if ($Action -eq 'Disable' -and $existing.State -in 2,4) {
            throw 'Transfer queued or running. Wait for completion before disabling.'
        }
        $existing.Enabled = ($Action -eq 'Enable')
        $existing = $root.GetTask($name)
        if ($existing.Enabled -ne ($Action -eq 'Enable')) { throw 'Unexpected scheduler state' }
    }
    $existing | Select-Object Name,Path,Enabled,State,NextRunTime,LastRunTime,LastTaskResult
    return
}
if ($Action -ne 'Enable') { Write-Output 'Not installed'; return }
$task = $service.NewTask(0)
$task.RegistrationInfo.Description = $description
$task.Principal.UserId = $identity.Name
$task.Principal.RunLevel = 0
$task.Principal.LogonType = 3
$task.Settings.DisallowStartIfOnBatteries = $false
$task.Settings.StopIfGoingOnBatteries = $false
$task.Settings.MultipleInstances = 2
$task.Settings.ExecutionTimeLimit = 'PT0S'
$task.Settings.StartWhenAvailable = $true
$trigger = $task.Triggers.Create(1)
$trigger.StartBoundary = (Get-Date).AddMinutes(1).ToString('yyyy-MM-ddTHH:mm:ss')
$trigger.Repetition.Interval = 'PT5M'
$login = $task.Triggers.Create(9)
$login.UserId = $identity.Name
$exec = $task.Actions.Create(0)
$exec.Path = $python
$exec.Arguments = $arguments
$exec.WorkingDirectory = $work
# TASK_CREATE only, interactive token, least privilege. Never update another task.
$root.RegisterTaskDefinition($name,$task,2,$identity.Name,$null,3,$null) | Select-Object Name,Enabled,NextRunTime
