# Storage and evidence management

## External calibration workspace

Keep the repository, builds, ordinary simulator and original assets on C:. For large calibration work verify D: is the TOSHIBA EXT USB volume, NTFS, writable and has sufficient space. Maintain at least 20 GB free on D: and 3 GB on C: throughout. Use D:\FlightSimulator\calibration-results for new timestamped results, telemetry, videos and ZIPs, D:\FlightSimulator\scratch for temporary calculations, D:\FlightSimulator\benchmarks for performance data and D:\FlightSimulator\handover for handover archives. Run large batches sequentially and verify compressed output before removing any new temporary copies. If the volume is unavailable, defer large writes. Ordinary execution must work without D:. Preserve unrelated contents and historical evidence on both drives. Historical ZIP migration is deferred and requires separate authorisation, per-file SHA-256 verification and an independent backup.

## Historical inventory

Pre-4F-L evidence lives under `C:\Project\GIT\FlightSimulator\build\calibration-results`. These ignored files are not delivered by cloning Git. Preserve a backup independently. The [index](ARCHIVE_INDEX.csv) contains 97 top-level and three nested ZIPs, 47,998,929,598 bytes combined. Nested compressed payloads can also occur inside parents. Size is a file inventory sum. All 100 received fresh whole-file SHA-256 and central-directory counts. Twenty matched hash text in adjacent local evidence. That does not imply a new complete CRC test of historical contents. ReportPath is a ZIP member or fallback Markdown lead. The three nested performance ZIPs lack a Markdown report. BaselineDependency is a comparison guide, not an exhaustive dependency graph.

The working corpus has exceeded 60 GB. Earlier approved cleanup in build/calibration-cleanup-audit_20261228_140831/CleanupResult.json recorded 13,498 removals and 31,261,201,449 logical bytes. It does not authorise further deletion. Extracted telemetry may be partial. 4F-C had 12 concurrent storage failures and serial retries. Estimate uncompressed member totals, paired runs, intermediates, video, temporary archive and spare filesystem headroom. Check `Get-PSDrive C` before each batch. Prefer serial runs and stream checksums. Keep manifests, raw failures, launch inputs, dependency paths, executable identities and referenced working files.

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
