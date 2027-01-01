"""FlightSimulator engineering jobs. Only explicit completion seals evidence."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import uuid
import zipfile

from calibration_root import Store, safe, usage, IDENTITY
from storage_files import atomic, lock, check_zip, child, publish, references, catalog

CATEGORIES = ('calibration-results', 'benchmarks', 'handover')
PENDING = ('READY', 'SYNCING', 'FAILED', 'CONFLICT')
MIB = 1024**2


def now():
    return datetime.now(timezone.utc).isoformat()


class Conflict(Exception):
    pass


def measure(path, tick=lambda: None, archive=None):
    before = safe(path).stat()
    h = hashlib.sha256()
    with path.open('rb') as f:
        while block := f.read(4*MIB):
            tick()
            h.update(block)
    result = dict(size=before.st_size, sha256=h.hexdigest())
    if archive is None:
        archive = path.suffix.lower() == '.zip'
    if archive:
        result['zip'] = check_zip(path, tick)
    after = path.stat()
    if (before.st_size, before.st_mtime_ns, before.st_ino) != (
            after.st_size, after.st_mtime_ns, after.st_ino):
        raise ValueError(f'Changed during read: {path}')
    return result


def tree(base, job):
    run = job['id']
    root = child(base, run)
    if root.is_dir():
        def error(exc):
            raise exc
        for folder, dirs, files in os.walk(root, onerror=error):
            for d in dirs:
                safe(Path(folder) / d)
            for name in sorted(files):
                yield safe(Path(folder) / name)
    for suffix in ('.zip', '_Review.zip', '_Verification.json'):
        p = safe(base / (run + suffix))
        if p.is_file():
            yield p


def snapshot(base, job, tick=lambda: None):
    def paths():
        return {p.relative_to(base).as_posix(): p for p in tree(base, job)}
    initial = paths()
    result = {k: measure(v, tick) for k, v in initial.items()}
    if not initial or paths() != initial:
        raise ValueError(f'Empty or unstable evidence: {base / job["id"]}')
    return result


def total(job):
    return sum(v['size'] for v in job.get('files', {}).values())


class Queue:
    def __init__(self, store, *, readonly=False):
        self.store = store
        if not readonly:
            store.init()
        self.home = store.home
        self.index = safe(self.home / 'pending-sync')
        self.pause = safe(self.home / 'paused')

    def record(self, key):
        if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_-]{0,79}_\d{8}_\d{6}_\d{3}', key):
            raise ValueError(f'Invalid job ID: {key}')
        return safe(self.index / (key + '.json'))

    def read(self, key):
        job = json.loads(self.record(key).read_bytes())
        if (job['id'] != key or job['category'] not in CATEGORIES
                or job['location'] not in ('LOCAL','EXTERNAL')):
            raise ValueError(key)
        base = self.home if job['location']=='LOCAL' else Path(job['output']).parent.parent
        if Path(job['output']) != base/job['category']/key or Path(job['scratch']) != base/'scratch'/key:
            raise ValueError('Job paths changed')
        for name in job.get('files', {}):
            if not (name.startswith(key+'/') or name in (key+'.zip', key+'_Review.zip', key+'_Verification.json')):
                raise ValueError('Unexpected evidence path')
            if '..' in Path(name).parts or ':' in name or '\\' in name:
                raise ValueError('Invalid evidence path')
        return job

    def jobs(self):
        return [self.read(p.stem) for p in sorted(self.index.glob('*.json'))]

    def save(self, job, state, error=''):
        job.update(state=state, updated=now(), error=error)
        atomic(self.record(job['id']), job)

    def reservations(self):
        running = [j for j in self.jobs() if j['state'] == 'RUNNING']
        return {k: sum(j['peak'] for j in running if j['location'] == k)
                for k in ('LOCAL', 'EXTERNAL')}

    def start(self, stage, category, estimates):
        if category not in CATEGORIES or not estimates or any(x < 0 for x in estimates.values()):
            raise ValueError('Bad job category or size')
        peak = sum(estimates.values())
        if not peak:
            raise ValueError('Supply peak estimates in MiB')
        with lock(self.home, 'sync' if category == 'benchmarks' else 'start'), lock(self.home, 'queue'):
            root = self.store.choose(peak, self.reservations())
            run = stage + datetime.now().strftime('_%Y%m%d_%H%M%S_%f')[:-3]
            record = self.record(run)
            output = safe(root / category / run)
            scratch = safe(root / 'scratch' / run)
            if record.exists() or output.exists() or scratch.exists() or list(tree(output.parent, {'id':run})):
                raise FileExistsError(run)
            job = dict(id=run, category=category, location='LOCAL' if root == self.home else 'EXTERNAL',
                       output=str(output), scratch=str(scratch), peak=peak, estimates=estimates,
                       state='RUNNING', updated=now(), error='')
            atomic(record, job, replace=False)
            try:
                self.guard(job)
                output.mkdir(parents=True)
                scratch.mkdir(parents=True)
            except Exception as exc:
                self.save(job, 'INCOMPLETE', str(exc))
                raise
            return job

    def guard(self, job):
        root = Path(job['output']).parent.parent
        if job['location'] == 'EXTERNAL':
            self.store.require(root)
        if self.store.guard(root, 256*MIB):
            print('Approaching preferred reserve', file=sys.stderr)

    def finish(self, key, failure=None):
        with lock(self.home, key):
            job = self.read(key)
            if job['state'] not in ('RUNNING', 'INCOMPLETE'):
                raise ValueError('Already sealed')
            if failure:
                self.save(job, 'INCOMPLETE', failure)
                return job
            try:
                self.guard(job)
                base = Path(job['output']).parent
                job['files'] = snapshot(base, job)
                self.guard(job)
                if job['location'] == 'EXTERNAL':
                    if snapshot(base, job) != job['files']:
                        raise ValueError('Changed external output')
                    self.guard(job)
                    self.receipt(job, 0)
                else:
                    self.save(job, 'READY')
            except BaseException as exc:
                self.save(job, 'INCOMPLETE', repr(exc))
                raise
            return job

    def receipt(self, job, copied):
        stamp = now()
        path = self.home / 'manifests' / (job['id'] + '-' + uuid.uuid4().hex + '.json')
        proof = dict(id=job['id'], category=job['category'], identity=IDENTITY,
                     verified=stamp, copied=copied, files=job['files'])
        atomic(path, proof, replace=False)
        job.update(verified=stamp, receipt=str(path))
        self.save(job, 'VERIFIED')

    def transfer(self, job, dry, verify):
        if job.get('receipt'):
            proof = json.loads(safe(Path(job['receipt'])).read_bytes())
            if proof['files'] != job['files'] or proof['id'] != job['id']:
                raise ValueError('Receipt mismatch')
        store = self.store
        ext = store.require()
        target = safe(ext / job['category'])
        local = job['location'] == 'LOCAL'
        base = self.home / job['category'] if local else target
        files = job['files']
        def tick():
            store.require(ext)
        if local:
            expected = {k:v for k,v in files.items() if k not in job.get('removed', [])}
            if snapshot(base, job) != expected:
                raise ValueError(f'Local evidence changed: {base / job["id"]}')
        existing = {p.relative_to(target).as_posix():p for p in tree(target, job)}
        extra = existing.keys() - files.keys()
        if extra:
            raise Conflict(f'Unexpected destination files in {target}: {sorted(extra)}')
        for name, path in existing.items():
            actual = measure(path, tick)
            if actual != files[name]:
                raise Conflict(f'{path}: expected {files[name]}, found {actual}. Preserve both and inspect.')
        missing = sorted(files.keys() - existing.keys())
        size = sum(files[n]['size'] for n in missing)
        if missing and (verify or not local or job.get('removed')):
            raise ValueError(f'Missing destination: {target / missing[0]}')
        if size or missing:
            store.guard(ext, size + self.reservations()['EXTERNAL'])
        if dry:
            return size
        for name in missing:
            self.copy(ext, child(base, name), child(target, name), files[name])
        if missing and snapshot(target, job, tick) != files:
            raise ValueError('Destination changed')
        if local and snapshot(base, job) != expected:
            raise ValueError('Local change during transfer')
        tick()
        if not verify or job['state'] != 'VERIFIED':
            self.receipt(job, size)
        return size

    def copy(self, ext, source, dest, expected):
        self.store.guard(ext, expected['size'])
        dest.parent.mkdir(parents=True, exist_ok=True)
        incoming = safe(ext / 'scratch' / 'sync-incoming')
        incoming.mkdir(parents=True, exist_ok=True)
        temp = incoming / (uuid.uuid4().hex + '.partial')
        with source.open('rb') as f, temp.open('xb') as out:
            while block := f.read(4*MIB):
                self.store.guard(ext, len(block))
                out.write(block)
            out.flush()
            os.fsync(out.fileno())
        if measure(temp, lambda: self.store.require(ext), 'zip' in expected) != expected:
            raise ValueError(f'Transfer mismatch: {temp}')
        self.store.require(ext)
        publish(temp, dest)

    def sync(self, dry=False, verify=False, auto=False, key=None):
        result = dict(bytes=0, jobs={}, errors={})
        with lock(self.home, 'sync', readonly=dry):
            jobs = self.jobs()
            if any(j['category']=='benchmarks' and j['state']=='RUNNING' for j in jobs):
                raise BlockingIOError('Benchmark active')
            if auto and (self.pause.exists() or self.store.mode == 'LOCAL' or not self.store.external()):
                return result
            if key:
                jobs = [self.read(key)]
            for job in jobs:
                state, run = job['state'], job['id']
                if verify:
                    if not job.get('receipt'):
                        result['errors'][run] = 'No verified receipt'
                        continue
                elif state not in PENDING or (auto and state == 'CONFLICT') or job['location'] != 'LOCAL':
                    continue
                if auto and self.pause.exists():
                    break
                try:
                    if not dry and not verify:
                        self.save(job, 'SYNCING')
                    size = self.transfer(job, dry, verify)
                    result['jobs'][run] = size
                    result['bytes'] += size
                except Exception as exc:
                    result['errors'][run] = repr(exc)
                    if not dry:
                        self.save(job, 'CONFLICT' if isinstance(exc, Conflict) else 'FAILED', repr(exc))
        return result

    def preflight(self, dry=False):
        """Foreground only. The normal sync lock arbitrates competing calls."""
        s = self.store
        warnings = []
        code = 0
        before = self.jobs()
        ready = [j['id'] for j in before if j['location'] == 'LOCAL'
                 and j['state'] in PENDING and j['state'] != 'CONFLICT']
        result = dict(dryRun=dry, eligible=ready, jobs={}, bytes=0, errors={}, busy=False)
        try:
            root = s.choose(reservations=self.reservations(), preview=dry)
        except OSError as exc:
            warnings.append(str(exc))
            root, code = None, 2
        try:
            if ready and root and root != self.home and not self.pause.exists():
                result.update(self.sync(dry=dry, auto=True))
                if result['errors']:
                    code = 1
                if not dry and not s.external():
                    warnings.append('Drive disconnected. Inspect remaining work.')
                    code = 1
            else:
                # Also report active transfers when the queue looked empty.
                with lock(self.home, 'sync', readonly=True):
                    pass
        except BlockingIOError as exc:
            result['busy'] = True
            warnings.append(str(exc))
            code = code or 1
        if result['errors'] or code == 1:
            try:
                root = s.choose(reservations=self.reservations(), preview=dry)
            except OSError as exc:
                root = None
                warnings.append(str(exc))
                code = 2
        info = self.status(cache_only=True)
        if info['identity'] and root == self.home and s.mode == 'AUTO':
            warnings.append('External capacity or write check failed. Using local workspace.')
            if ready:
                code = code or 1
        if info['localFree'] < s.cfg['preferredGiB'] * 1024**3:
            warnings.append('Below preferred local free space')
        if info['available'] < info['required']:
            warnings.append('Cache incomplete. Check required baselines before comparison.')
        if info['paused'] and ready:
            warnings.append('Automatic transfer paused')
        if any(state == 'CONFLICT' for state, _ in info['attention'].values()):
            warnings.append('Evidence conflict requires manual review')
            code = code or 1
        if not dry and s.mode != 'LOCAL' and root and root != self.home and info['pending'] and not info['paused']:
            warnings.append('Pending work remains. Inspect job states before retry.')
            code = code or 1
        info.update(result, root=str(root) if root else None, warnings=warnings,
                    baselineScope='cache', exitCode=code)
        return info, code

    def cleanup(self, key, apply=False):
        # Only explicit disposable copies inside a run, also present in its local Full ZIP.
        with lock(self.home, 'sync'):
            job = self.read(key)
            if job['state'] != 'VERIFIED' or job['location'] != 'LOCAL':
                raise ValueError('Requires verified local and external evidence')
            self.transfer(job, False, True)
            base = self.home / job['category']
            full = base / (key + '.zip')
            eligible = {}
            for name, meta in job['files'].items():
                if (name in job.get('removed', []) or not name.startswith(key+'/disposable/')
                        or not name.endswith('.tmp') or not full.is_file()):
                    continue
                path = child(base, name)
                with zipfile.ZipFile(full) as z:
                    member = name[len(key)+1:]
                    if member not in z.namelist():
                        continue
                    with z.open(member) as f:
                        if hashlib.file_digest(f, 'sha256').hexdigest() != meta['sha256']:
                            continue
                eligible[str(path)] = meta['size']
                if apply:
                    self.store.require()
                    if measure(path) != meta:
                        raise ValueError('Changed scratch')
                    path.unlink()
                    job.setdefault('removed', []).append(name)
                    self.save(job, 'VERIFIED')
            return dict(verified=True, apply=apply, files=eligible, bytes=sum(eligible.values()))

    def status(self, *, cache_only=False):
        s = self.store
        ext, jobs = s.external(), self.jobs()
        pending = [j for j in jobs if j['state'] in PENDING and j['location']=='LOCAL']
        return dict(mode=s.mode, external=str(ext) if ext else 'absent or unrecognised',
                    identity=IDENTITY if ext else None, externalFree=s.free(ext) if ext else None,
                    localFree=s.free(self.home), used=usage(self.home), paused=self.pause.exists(),
                    pending=[j['id'] for j in pending], pendingBytes=sum(map(total,pending)),
                    lastSync=max((j['verified'] for j in jobs if j.get('verified') and
                                  j['location']=='LOCAL'), default=None),
                    attention={j['id']:[j['state'],j['error']] for j in jobs if j['state']!='VERIFIED'},
                    available=sum(r['status']=='OK' for r in references(s, cache_only=cache_only)), required=len(catalog()),
                    recoverableUpperBound=sum(m['size'] for j in jobs if j['state']=='VERIFIED'
                        and j['location']=='LOCAL' for n,m in j['files'].items() if
                        n.startswith(j['id']+'/disposable/') and n.endswith('.tmp')
                        and n not in j.get('removed',[])))


def run_child(q, job, command):
    output, scratch = job['output'], job['scratch']
    env = dict(os.environ, FLIGHTSIM_RUN_DIR=output, FLIGHTSIM_SCRATCH=scratch,
               TEMP=scratch, TMP=scratch, TMPDIR=scratch)
    args = [a.replace('{output}', output).replace('{scratch}', scratch) for a in command]
    child_process = None
    try:
        child_process = subprocess.Popen(args, env=env)
        while child_process.poll() is None:
            q.guard(job)
            time.sleep(1)
        if child_process.returncode:
            raise RuntimeError(f'Producer exit {child_process.returncode}')
    except BaseException as exc:
        if child_process is not None and child_process.poll() is None:
            child_process.terminate()
            child_process.wait()
        q.finish(job['id'], repr(exc))
        raise
    return q.finish(job['id'])


def main(argv):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode', choices=['AUTO','LOCAL','EXTERNAL'])
    p.add_argument('--offline', action='store_true')
    sub = p.add_subparsers(dest='cmd', required=True)
    sub.add_parser('preflight').add_argument('--dry-run', action='store_true')
    for name in ('status','auto','pause','resume','prepare','baselines'):
        sub.add_parser(name)
    for name in ('start','run'):
        a = sub.add_parser(name)
        a.add_argument('stage')
        a.add_argument('--category', choices=CATEGORIES, default=CATEGORIES[0])
        for field in ('telemetry','scratch','archives','temp'):
            a.add_argument('--'+field+'-mib', type=int, default=0)
    for name in ('finish','fail','check','cleanup'):
        a = sub.add_parser(name)
        a.add_argument('job')
        if name == 'cleanup':
            a.add_argument('--apply', action='store_true')
    for name in ('sync','verify'):
        a = sub.add_parser(name)
        a.add_argument('--job')
        if name == 'sync':
            a.add_argument('--dry-run', action='store_true')
    a = sub.add_parser('baseline')
    a.add_argument('archive')
    a.add_argument('member')
    a.add_argument('--out', type=Path)
    split = argv.index('--') if '--' in argv else len(argv)
    args = p.parse_args(argv[:split])
    command = argv[split+1:]
    cmd = args.cmd
    if bool(command) != (cmd=='run'):
        p.error('Use run STAGE [options] -- producer arguments')
    s = Store(args.mode, args.offline)
    q = Queue(s, readonly=cmd == 'status' or getattr(args, 'dry_run', False))
    status = 0
    if cmd == 'preflight':
        result, status = q.preflight(args.dry_run)
    elif cmd == 'status':
        result = q.status()
    elif cmd in ('start','run'):
        estimates = {k.removesuffix('_mib'):v*MIB for k,v in vars(args).items() if k.endswith('_mib')}
        job = q.start(args.stage, args.category, estimates)
        if cmd == 'run':
            print(json.dumps(job), flush=True)
            job = run_child(q, job, command)
        result = job
    elif cmd in ('finish','fail'):
        result = q.finish(args.job, 'Abandoned by operator' if cmd=='fail' else None)
    elif cmd == 'check':
        result = q.read(args.job)
        if result['state'] != 'RUNNING':
            raise ValueError('Not running')
        q.guard(result)
    elif cmd in ('pause','resume'):
        if cmd == 'pause':
            atomic(q.pause, b'paused')
        else:
            q.pause.unlink(missing_ok=True)
        result = dict(paused=q.pause.exists())
    elif cmd in ('sync','verify','auto'):
        auto = cmd == 'auto'
        try:
            result = q.sync(getattr(args,'dry_run',False), cmd=='verify', auto, getattr(args,'job',None))
        except BlockingIOError:
            if auto:
                return 0
            raise
        status = int(bool(result['errors']))
        if auto and (result['jobs'] or status):
            atomic(q.home/'logs'/('auto-'+uuid.uuid4().hex+'.json'), dict(at=now(), **result))
    elif cmd == 'cleanup':
        result = q.cleanup(args.job, args.apply)
    else:
        selected = catalog()
        if cmd == 'baseline':
            selected = [r for r in selected if (r['archive'], r['member'])==(args.archive,args.member)]
            if len(selected)!=1:
                raise ValueError(f'Unpinned or ambiguous reference: {args.archive}/{args.member}')
        with lock(q.home, 'cache'):
            result = list(references(s, cmd=='prepare', selected))
        status = int(any(row['status']!='OK' for row in result))
        if cmd == 'baseline' and not status and args.out:
            row = result[0]
            path = Path(row['path'])
            if path.suffix.lower()=='.zip':
                with zipfile.ZipFile(path) as z:
                    data = z.read(row['member'])
            else:
                data = path.read_bytes()
            if hashlib.sha256(data).hexdigest()!=row['sha256']:
                raise ValueError('Changed baseline')
            atomic(args.out.absolute(), data, replace=False)
    print(json.dumps(result, indent=2))
    return status


if __name__ == '__main__':
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(2)
