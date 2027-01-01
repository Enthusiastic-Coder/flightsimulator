# Codex storage workflow and offline operating guide

Use the [storage architecture](STORAGE_MANAGEMENT.md) and [retention policy](STORAGE_MANAGEMENT.md#retention). The simulator needs neither Codex nor the engineering drive. This workflow applies to each engineering request within an existing chat and to fresh chats.

## Before engineering work

Run from the Windows repository root. Use the host volume view. A restricted shell may hide the drive.

```powershell
.\tools\Storage.cmd preflight
```

- At home AUTO chooses the recognised writable volume. Eligible sealed local jobs transfer synchronously. Wait for verification. Reconnection alone does nothing.
- Away from home AUTO uses C:\Project\FlightSimulatorStorage immediately. Confirm capacity and required pins. Continue independent work. Use managed start/check/finish or run and report pending count and bytes. The next connected preflight handles sealed jobs. No historical collection scan is needed for preflight.
- Read-only or no-write work uses preflight --dry-run. For deliberately offline work use --offline preflight --dry-run and keep --offline on subsequent commands as applicable. Preview estimates bytes, inspects existing destinations and skips write probes, receipts and publication. It cannot guarantee writability. Preview is a snapshot.
- Explicit --mode LOCAL suppresses preflight transfer. --mode EXTERNAL requires the recognised volume. USB absence under AUTO is normal. Forced offline previews can show a different root from subsequent online commands.
- Report mode, root, jobs, bytes, pending, cache coverage and warnings. Example — AUTO on Toshiba. Verified one job (1,345 bytes). Nothing pending. 102/102 references cached.
- Exit 0 means normal operation or preview, including deliberate pause or ordinary absence. Inspect warnings and attention. Exit 1 requires review of a transfer, conflict, busy lock or deferred eligible work. Exit 2 means unavailable required root, hard reserve, invalid configuration or operational error. Check reported root before using it. Job admission separately checks estimated peak. Avoid unrelated work on the same volume during sensitive timing.

## Manual commands and recovery

```powershell
.\tools\Storage.cmd status
.\tools\Storage.cmd preflight --dry-run
.\tools\Storage.cmd sync --dry-run
.\tools\Storage.cmd sync
.\tools\Storage.cmd verify --job ID
.\tools\Storage.cmd prepare
.\tools\Storage.cmd --offline baselines
.\tools\Storage.cmd pause
.\tools\Storage.cmd resume
.\tools\Storage.cmd cleanup ID
.\tools\CalibrationAutoSync.ps1 Status
```

Replace ID with a ledger ID. Status may resolve uncached historical references. Preflight checks compact cache members only. Prepare explicitly fills missing pins. Omit --job ID to verify all receipts, potentially expensive. Manual sync is immediate even while automatic transfer is paused. Resume only clears the pause. No command here enables scheduling. Cleanup is a preview. Substantial cleanup needs a separate explicit request.

After loss of the drive, keep original files and partial copies. Inspect attention and receipts. Reconnect the recognised drive and retry preflight. Identical published files are reused. READY, stale SYNCING and FAILED local jobs can retry. For CONFLICT preserve both versions, investigate expected and actual hashes, then use a fresh run or explicitly resolved sync --job ID. Do not seal active or incomplete outputs automatically. See [recovery](STORAGE_MANAGEMENT.md#recovery).

## Scheduler restoration only on explicit request

The matching per-user task in the Task Scheduler root is disabled and retained. No recurring service, USB listener, session-start worker or timer replaces it. To restore its former sign-in and five-minute schedule **only on explicit user request**, inspect the trusted repository and Python path, then run the following.

```powershell
.\tools\CalibrationAutoSync.ps1 Preview
.\tools\CalibrationAutoSync.ps1 Status
.\tools\CalibrationAutoSync.ps1 Enable
.\tools\CalibrationAutoSync.ps1 Status
```

Enable restores the matching task or installs it if absent. Disable changes its enabled flag after it is idle. Neither command modifies unrelated tasks. Never run an archived version of this script to disable scheduling. Older releases unregistered the task.
