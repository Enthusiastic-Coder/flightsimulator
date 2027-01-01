# Storage and evidence management

## Storage architecture

Keep the repository, builds, simulator, SDK and original assets on C:. Use tools/Storage.cmd status and the managed run or start/check/finish workflow for every new batch. AUTO prefers the identity-verified writable Toshiba, otherwise uses C:\Project\FlightSimulatorStorage. Continue offline when capacity and pinned references permit. Cache references with prepare, check --offline baselines, report missing comparisons individually. Budget scratch, raw, archives and temporary copies together. Keep 30 GiB preferred and 20 GiB hard free on C:, 50 GiB maximum workspace, 20 GiB free externally. Run large batches sequentially. Seal closed evidence, queue local jobs for verified one-way sync, keep originals. Preserve the split history, 279 local ZIP backups, unmatched originals and build/storage-migration/20270101_092440_059 restore kit. Never restart bulk migration or replay old cleanup scripts.

Python 3.12+ on Windows. The simulator never calls these tools. Use tools/Storage.cmd from the repo, or python -B tools/storage.py. Options precede the command. --mode AUTO, LOCAL or EXTERNAL overrides FLIGHTSIM_STORAGE_MODE then settings.json. LOCAL selects local new jobs. EXTERNAL fails closed. --offline or FLIGHTSIM_OFFLINE=1 simulates absence even for sync in that process. An independent task can still run unless paused.

Optional C:\Project\FlightSimulatorStorage\settings.json example

```json
{"mode":"AUTO","preferredGiB":30,"minimumGiB":20,"budgetGiB":50,"externalGiB":20,"cacheMiB":256,"baseline":""}
```

Maintain the reserves above. Increase budgets only after sizing the disk. Estimates use binary MiB. Account for uncompressed telemetry including recordings, scratch high water, both final ZIPs and simultaneous temporary ZIPs. Use comparable prior runs and margin. The two short film and render cases alone used ~19.4 MB raw, ~17.1 MB archives and ~201 MB staged assets. Pending data already counts in workspace and physical use. Active peaks are additionally reserved conservatively. The monitored runner samples free capacity and usage between writes with a 256 MiB cushion. This is advisory against sudden large writes. Bound bursts and split jobs.

Identity requires volume GUID 3014198c-0000-0000-0000-100000000000, serial 314757703, NTFS, TOSHIBA EXT and the existing FlightSimulator/calibration-results folder on a local mount. Drive letter may change between jobs. No registration or unknown drive initialisation. Do not use junctions. The local queue, logs, manifests, configuration and baseline-cache stay on C:. Both roots support calibration-results, scratch, benchmarks and handover. Historical reads also use retained build/calibration-results. Keep storage-migration independent.

## Everyday operation

```powershell
.\tools\Storage.cmd status
.\tools\Storage.cmd prepare
.\tools\Storage.cmd --offline baselines
.\tools\Storage.cmd run References --telemetry-mib 16 --scratch-mib 8 --archives-mib 8 --temp-mib 8 -- python tests/CircularReferences.py "{output}\References"
```

Prepare only when references change or the cache is missing. Normal startup, compilation and debugging require no setup. Check exit codes. Zero indicates successful command execution, 1 a comparison/transfer issue, 2 invalid arguments or operational failure. Inspect attention even with successful status. The run wrapper passes {output}, {scratch}, FLIGHTSIM_RUN_DIR, FLIGHTSIM_SCRATCH and process temp variables, waits for a single foreground producer and seals on zero exit. No detached writers. Use --category benchmarks or handover where appropriate.

For several steps use start STAGE with the same estimates, save its JSON id, output and scratch. Pass output subdirectories to each comparator, simulator fixture and report writer. Use check ID between bounded steps. Only use finish ID after closing writers, inspecting results and packaging. Use fail ID for aborts. Include all substantive files below output. Only ID.zip, ID_Review.zip and ID_Verification.json beside it also belong to that job. Put other receipts inside output. Scratch is excluded, never the sole home of a failure. New ZIPs should contain root Manifest.csv with file,bytes,sha256 covering every other entry. Never edit a sealed run. Record a new revision instead.

Use baselines for exact catalog entries. Use baseline ARCHIVE MEMBER --out NEW_PATH for one, with a fresh parent already present. Search the configured FLIGHTSIM_BASELINE or settings baseline (legacy FLIGHTSIM_CALIBRATION_ROOT for reads), revision-keyed cache, retained local release and registered external release. An override must contain the named archive or revision/member layout. Missing paths fall through, a present wrong digest stops that comparison. Prepare populates missing pinned files only. Do not overwrite baselines or infer a pass from a missing control.

## Synchronisation

```powershell
.\tools\Storage.cmd sync --dry-run
.\tools\Storage.cmd sync
.\tools\Storage.cmd verify
.\tools\Storage.cmd pause
.\tools\Storage.cmd resume
.\tools\CalibrationAutoSync.ps1 Status
```

The reversible task FlightSimulator Calibration Sync followed by the user SID runs at login and every five minutes while signed in, including on battery. Use Preview for the absolute command, Enable to install, Disable to unregister. It runs the registering user's Python with -E -s -B "C:\Project\GIT\FlightSimulator\tools\storage.py" auto in C:\Project\GIT\FlightSimulator with an interactive limited token. Use a trusted checkout. Disable before switching to untrusted code or relocating Python. No service. Session start also dispatches pending work independently in AUTO. Pause persists across sessions and acts between jobs. Resume rechecks the queue. Manual sync is explicit even while paused. Benchmarks reserve the sync lock during admission and block new transfers while RUNNING. Wait for an existing transfer before timing. Only one transfer worker can hold the OS lock.

Atomic pending-sync JSON is the job ledger. VERIFIED records remain for audit and leave pending totals. Logs for automatic attempts with work are under logs, receipts under manifests. Inspect Task Scheduler for launcher failures. Use sync --job ID or verify --job ID for one. Verification requires a completed receipt. Use status for unfinished runs. Direct external outputs are verified in place and have no automatic C: replica.

## Recovery

No mirror or delete-on-sync. READY, stale SYNCING and FAILED local jobs retry. CONFLICT requires review and explicit sync. Compare the hashes and paths in the job error. Preserve both versions, resolve into a fresh run if necessary. Existing identical bytes are read back and reused. Transfers flush then reopen unique files under external scratch/sync-incoming. A failed partial is isolated and never trusted. Retry starts that file afresh. Publication is per file, so rely on the local verification receipt for whole-job completion. Every ZIP gets streamed CRC, entry sizes and SHA-256 checks against supported manifests. Verify whole-file digests again before relying on remote data. Unsupported private manifest formats require additional checks.

After unplug or process death inspect status. Restore the same device and retry sync. Failed sync never deletes local files. Ignore orphan .write-* and .partial files pending inspection. RUNNING records survive an abrupt exit. Confirm all producers stopped before fail ID. INCOMPLETE evidence stays outside sync until independently checked and explicitly finished. After external job loss, inspect real files at the original mount. Recover the original letter or start fresh. Missing in-flight bytes cannot be promised. For a lost local ledger use the retained manifests and preserved local outputs for manual revalidation before starting a fresh job.

## Retention

No historical paths enter cleanup. Keep pending, failed, unique, independent backup, baseline, engineering report, media, manifest, receipt, Full and Review files. Keep newly synced local originals by default. External-only jobs still need separate backup. Excluded scratch stays local to its job volume and needs separate review.

Only designate newly generated reproducible duplicates in output/disposable ending in .tmp. Never put failure evidence there. After sync, tools\Storage.cmd cleanup ID previews exact path, bytes and verification. Review first. cleanup ID --apply removes only eligible individual files after fresh verification of both stores and a byte-identical member under disposable/ in the local Full ZIP. Removed entries are recorded. No automatic substantive deletion. If cleanup itself is interrupted, check the retained archive before restoring missing files. Status gives an upper bound. A zero estimate is normal.

## Current split • 2027-01-01

The owner stopped the long bulk transfer and accepted split storage before 4F-D2. All 279 historical ZIPs remain on C: and have verified D: replicas. The [archive index](ARCHIVE_INDEX.csv) points to the Toshiba copies. Of 142,185 source files, 3,342 have direct copies and 49,891 more have exact-path members in those ZIPs. Removed 35,758 duplicate CSV/BIN extracts (93,900,694,000 bytes) only after both copies passed verification. 88,952 original paths are local-only. Within that set, 10,317 files (23,629,355,790 bytes) lack any verified external content match. Do not remove them. The D: tree is incomplete. Restore via the kit or read retained C: originals. Do not restart bulk migration without a new request. All 30 CTests, isolated normal launch, unavailable-root launch and EGLL/LXGB smoke tests passed. Physical disconnection was not tested.

See ApprovalRequired.csv and LocalOnlyPaths.csv in the migration report. A blank externalPath in the restore manifest resolves to C: even if the selector finds D:. The proof of restoration covers file bytes, original relative paths and last-write times. It does not restore junctions or owner-specific NTFS permissions. No supplemental ZIPs were created.

## Historical inventory

Pre-migration evidence was originally written under `C:\Project\GIT\FlightSimulator\build\calibration-results`. These ignored files are not delivered by cloning Git. Preserve a backup independently. The earlier [index](ARCHIVE_INDEX.csv) snapshot contained 97 top-level and three nested ZIPs, 47,998,929,598 bytes combined. Nested compressed payloads can also occur inside parents. Size is a file inventory sum. All 100 received fresh whole-file SHA-256 and central-directory counts. Twenty matched hash text in adjacent local evidence. That does not imply a new complete CRC test of historical contents. ReportPath is a ZIP member or fallback Markdown lead. The three nested performance ZIPs lack a Markdown report. BaselineDependency is a comparison guide, not an exhaustive dependency graph.

The working corpus has exceeded 60 GB. Earlier approved cleanup in build/calibration-cleanup-audit_20261228_140831/CleanupResult.json recorded 13,498 removals and 31,261,201,449 logical bytes. It does not authorise further deletion. Extracted telemetry may be partial. 4F-C had 12 concurrent storage failures and serial retries. Estimate uncompressed member totals, paired runs, intermediates, video, temporary archive and spare filesystem headroom. Check `tools\Storage.cmd status` before each batch. Prefer serial runs and stream checksums. Keep manifests, raw failures, launch inputs, dependency paths, executable identities and referenced working files.

## Restore one member

Use a trusted local archive. Match its recorded hash, check dependencies and select the exact member by name. Verify the member against a retained manifest when available. Never blindly extract an archive over an accepted tree.

```powershell
$entry = Import-Csv docs/calibration/ARCHIVE_INDEX.csv | Where-Object { $_.Stage -eq 'AirbusStage4FStructuralContact' -and $_.ArchiveType -eq 'Full' }
if ((Get-FileHash $entry.AbsolutePath).Hash -ne $entry.SHA256) { throw 'Changed archive' }
python -c "import sys,zipfile,pathlib; z=zipfile.ZipFile(sys.argv[1]); n,=[n for n in z.namelist() if n.split('/')[-1]=='Impact.json']; data=z.read(n); z.close(); pathlib.Path(sys.argv[2]).open('xb').write(data)" $entry.AbsolutePath "$fresh\Impact.json"
```

## Package a reviewed scratch evidence directory

Close writers first. Filter out private configuration and unrelated files. Run this example with Python 3.12 and a small fresh directory from [build](../BUILD_AND_TEST.md). For large telemetry use streamed hashing and ZIP64. Curate Review separately with all essential evidence and an omission list. Store the external receipt beside each ZIP.

```powershell
@'
import hashlib, sys, zipfile, pathlib
root=pathlib.Path(sys.argv[1])
out=root.with_name(root.name+'.zip')
files={p.relative_to(root).as_posix():p for p in root.rglob('*') if p.is_file()}
def digest(data):
    return hashlib.sha256(data).hexdigest()
expected={n:digest(p.read_bytes()) for n,p in files.items()}
assert files and 'SHA256SUMS.txt' not in files
manifest=''.join(f'{h}  {n}\n' for n,h in sorted(expected.items()))
with zipfile.ZipFile(out,'x',zipfile.ZIP_DEFLATED) as z:
    for n,p in files.items():
        z.write(p,n)
    z.writestr('SHA256SUMS.txt',manifest)
with zipfile.ZipFile(out) as z:
    assert len(z.infolist())==len(files)+1 and z.testzip() is None
    assert z.read('SHA256SUMS.txt').decode()==manifest
    for n,p in files.items():
        assert z.getinfo(n).file_size==p.stat().st_size and digest(z.read(n))==expected[n]
with out.open('rb') as f:
    print(out,out.stat().st_size,len(files)+1,hashlib.file_digest(f,'sha256').hexdigest())
'@ | python - $fresh
```

Only consider later cleanup after explicit approval, byte-identical retained archive proof, restoration checks and confirming no active consumer depends on those extracted files. Never assume two similarly named runs are equivalent.

## Stage 4F-A • 2026-12-31

The previous inventory of 100 historical ZIPs predates the two 4F-A deliverables. The stage also retains intermediate verified batch ZIPs locally. These nested evidence containers are included in Full and are not additional top-level releases. Preserve the external ArchiveVerification.json and historical archives. Desktop contains asset junctions and is excluded from packaging. Never recursively clean through those links.

## Stage 4F-D wheel results

The two 4F-D releases follow the 102 prior top-level archives. Internal verified batches from this study are included in Full. Desktop under the run directory contains junctions to deployed assets and must be excluded from recursive operations. Retain ArchiveVerification.json outside the archives. Review inputs, scripts and original paths before reproduction.

## Resolving and restoring evidence

The normal simulator never reads the engineering selector. The repo, deployment, SDK and original models and terrain remain on C:. [Root selector](../../tools/calibration_root.py) is a Python 3.12 utility for scripts. With no override it prefers the registered Toshiba NTFS serial 314757703. If unavailable it can read retained local evidence. Pass --local explicitly to use C:. Set FLIGHTSIM_CALIBRATION_ROOT only to a trusted absolute staging or restored evidence directory. A bad override fails closed. For output check health, free capacity on both drives and estimated working space in addition to the selector check. Do not redirect ordinary runtime asset paths. Do not run from an archive's Desktop directory or recreate its junctions.

Use the migration kit at build\storage-migration\20270101_092440_059 or its matching external report. Verify RestoreManifest.csv.gz against its receipt. Each row maps an original relative filename, size, SHA-256 and NTFS nanosecond timestamps to direct files or exact archive members. A stored member may have a different path from the requested logical file. The restore utility recreates the requested name, opens output exclusively and checks the resulting size and digest. For a disconnected restore use --local and fresh space on C: with sufficient headroom. The separate 4F-L study originated on D: and is outside this local recovery set.

```powershell
$kit = 'build\storage-migration\20270101_092440_059'
$ledger = Join-Path $kit 'RestoreManifest.csv.gz'
if ((Get-FileHash $ledger -Algorithm SHA256).Hash -ne (Get-Content "$ledger.sha256").Trim()) { throw 'Ledger changed' }
$job = .\tools\Storage.cmd start Restore --scratch-mib 64 --telemetry-mib 64 | ConvertFrom-Json
if ($LASTEXITCODE) { throw 'Inspect storage status' }
$folder = Join-Path $job.scratch 'Extract'
New-Item -ItemType Directory -Path $folder -ErrorAction Stop
python tools/restore_calibration.py $ledger 'VehicleStaticFrictionStage4FE_20261231_203237_075\EngineeringReport.md' $folder
if ($LASTEXITCODE) { throw 'Inspect failed restore' }
Copy-Item -LiteralPath $folder -Destination (Join-Path $job.output 'Report') -Recurse
.\tools\Storage.cmd finish $job.id
```

A selection can also be one run directory. Supply a new destination for every attempt. Inspect [the archive index](ARCHIVE_INDEX.csv) before comparison. When an old comparator assumes the repo above build or hard-codes C:, use a reviewed working copy of the script and supply explicit paths. A selector does not rewrite legacy code. Never run old cleanup scripts to restore data. The Windows volume GUID, reserve readings, retained evidence and conflicts are recorded in the migration report. A copy elsewhere on the same drive is insufficient protection against drive loss.
