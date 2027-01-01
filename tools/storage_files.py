"""Durable local metadata, fail-closed ZIP verification and pinned reference lookup."""
from contextlib import contextmanager
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import uuid
import zipfile

from calibration_root import LOCAL, safe, GIB, usage


def digest(path):
    with safe(path).open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def child(root, name):
    p = Path(name)
    if not p.parts or p.anchor or '..' in p.parts or ':' in str(p) or any(Path(x).is_reserved() for x in p.parts) or any(
            x.endswith((' ', '.')) or x in ('', '.') for x in p.parts):
        raise ValueError(f'Invalid relative path {name}')
    return safe(root / p)


def publish(temp, path):
    # Both paths are on the same volume. Never replace evidence.
    if os.name == 'nt':
        os.rename(temp, path)
    else:
        os.link(temp, path)
        temp.unlink()


def atomic(path, data, *, replace=True):
    safe(path)
    temp = path.with_name('.write-' + uuid.uuid4().hex)
    with temp.open('xb') as f:
        f.write(data if isinstance(data, bytes) else json.dumps(data, indent=2).encode())
        f.flush()
        os.fsync(f.fileno())
    if replace:
        os.replace(temp, path)
    else:
        publish(temp, path)


@contextmanager
def lock(home, key, *, readonly=False):
    path = safe(home / (key + '.lock'))
    if readonly and not path.exists():
        yield
        return
    with path.open('rb' if readonly else 'a+b') as f:
        f.seek(0)
        try:
            if os.name == 'nt':
                import msvcrt
                msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise BlockingIOError(f'{key} already running') from exc
        yield  # kernel releases lock on close, including process exit


def check_zip(path, tick=lambda: None):
    """Read every central-directory member through EOF, including its CRC."""
    result = {}
    with zipfile.ZipFile(path) as z:
        for info in z.infolist():
            tick()
            n = info.filename
            if n in result:
                raise ValueError(f'Duplicate member {n}')
            size = 0
            h = hashlib.sha256()
            with z.open(info) as src:
                while block := src.read(4 * 1024**2):
                    tick()
                    size += len(block)
                    h.update(block)
            if size != info.file_size:
                raise ValueError(n)
            result[n] = size, h.hexdigest()
        if not result or len(result) != len(z.infolist()):
            raise ValueError('Missing ZIP entries')
        checked = 0
        for manifest in result:
            key = manifest.lower()
            if key not in ('manifest.csv', 'sha256sums.txt', 'manifest.json',
                           'archivemanifest.json', 'reviewmanifest.json', 'fullmanifest.json',
                           'fullarchivemanifest.json', 'reviewarchivemanifest.json'):
                continue
            text = z.read(manifest).decode('utf-8-sig')
            if key.endswith('.txt'):
                rows = []
                for line in text.splitlines():
                    if line.strip():
                        h, n = line.split(None, 1)
                        rows.append((n.lstrip('*'), None, h))
            else:
                if key.endswith('.csv'):
                    data = list(csv.DictReader(io.StringIO(text)))
                else:
                    obj = json.loads(text)
                    data = obj if isinstance(obj, list) else obj.get('files', obj.get('included', obj.get('entries', obj)))
                if isinstance(data, dict):
                    data = [dict(v, path=n) if isinstance(v, dict)
                            else dict(path=n, **({'bytes': v} if isinstance(v, int) else {'sha256': v}))
                            for n, v in data.items()]
                rows = [(r.get('path') or r.get('file') or r.get('name'),
                         r.get('bytes', r.get('size')), r.get('sha256')) for r in data]
            seen = set()
            for name, size, h in rows:
                if (not name or name in seen or name not in result or (not h and size is None)
                        or (key == 'manifest.csv' and (not h or size is None))):
                    raise ValueError(f'Bad manifest reference: {name}')
                seen.add(name)
                if ((size is not None and int(size) != result[name][0])
                        or (h and h.lower() != result[name][1])):
                    raise ValueError(f'Bad manifest checksum: {name}')
                checked += int(bool(h))
            if not rows or (key in ('manifest.csv', 'sha256sums.txt')
                            and seen != set(result) - {manifest}):
                raise ValueError('Incomplete ZIP manifest')
    return dict(entries=len(result), crc=len(result), hashes=checked)


CATALOG = Path(__file__).with_name('offline_baselines.json')


def catalog():
    return json.loads(CATALOG.read_text())


def references(store, prepare=False, selected=None, history=LOCAL, *, cache_only=False):
    """Resolve exact pinned members. Explicit overrides fail closed on mismatch."""
    cache = store.home / 'baseline-cache'
    override = os.getenv('FLIGHTSIM_BASELINE') or store.cfg['baseline'] or os.getenv('FLIGHTSIM_CALIBRATION_ROOT')
    used = usage(cache) if cache.is_dir() else 0
    checked = set()
    for row in catalog() if selected is None else selected:
        name, member, rev = row['archive'], row['member'], row['revision']
        key = Path(rev) / member
        dst = child(cache, key)
        path = None
        try:
            def locate():
                if override and not cache_only:
                    yield 'explicit', Path(override)
                yield 'cache', cache
                if cache_only:
                    return
                yield 'local', history
                if store.mode != 'LOCAL' and (ext := store.external()):
                    yield 'external', ext / 'calibration-results'
            for source, base in locate():
                direct = child(base, key)
                path = child(base, name)
                if direct.is_file():
                    data = direct.read_bytes()
                    path = direct
                elif source != 'cache' and path.is_file():
                    if (path, rev) not in checked:
                        if digest(path) != rev:
                            raise ValueError(f'Wrong archive revision: {path}')
                        checked.add((path, rev))
                    with zipfile.ZipFile(path) as z:
                        data = z.read(member)
                else:
                    continue
                if len(data) != row['size'] or hashlib.sha256(data).hexdigest() != row['sha256']:
                    raise ValueError(f'Wrong member revision: {path}')
                if prepare and not dst.exists():
                    if used + len(data) > store.cfg['cacheMiB'] * GIB / 1024:
                        raise ValueError('Cache budget exceeded')
                    store.guard(store.home, len(data))
                    dst.parent.mkdir(parents=True, exist_ok=True)
                    atomic(dst, data, replace=False)
                    if digest(dst) != row['sha256']:
                        raise ValueError('Cache verification failed')
                    used += len(data)
                yield dict(row, source=source, path=str(path), status='OK')
                break
            else:
                raise FileNotFoundError(f'{name} / {member} ({rev})')
        except (OSError, KeyError, ValueError, zipfile.BadZipFile) as exc:
            yield dict(row, source='unavailable', path=str(path or ''), status=str(exc))
