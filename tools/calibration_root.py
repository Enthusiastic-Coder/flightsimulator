"""Shared Windows engineering storage policy. The simulator never imports it."""
import argparse
import csv
import ctypes
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile

REPO = Path(__file__).resolve().parents[1]
LOCAL = REPO / 'build/calibration-results'  # retained history, never an output root
HOME = Path('C:/Project/FlightSimulatorStorage')
GIB = 1024 ** 3
GUID = '3014198c-0000-0000-0000-100000000000'
IDENTITY = (GUID, 314757703, 'NTFS', 'TOSHIBA EXT')
CATEGORIES = dict(CalibrationResults='calibration-results', Scratch='scratch',
                  Benchmarks='benchmarks', Handover='handover',
                  HistoricalEvidence='calibration-results', BaselineCache='baseline-cache',
                  SynchronisationLogs='logs')
DEFAULTS = dict(mode='AUTO', preferredGiB=30, minimumGiB=20, budgetGiB=50,
                externalGiB=20, cacheMiB=256, baseline='')
VARIABLE = 'FLIGHTSIM_CALIBRATION_ROOT'


def safe(path):
    """Reject every existing reparse component, including junctions."""
    for p in (path, *path.parents):
        try:
            s = p.lstat()
        except FileNotFoundError:
            continue
        if getattr(s, 'st_file_attributes', 0) & 1024 or p.is_symlink():
            raise ValueError(f'Unexpected link: {p}')
    return path


def usage(root):
    total = 0
    for folder, sub, names in os.walk(root, onerror=lambda e: (_ for _ in ()).throw(e)):
        for name in sub:
            safe(Path(folder) / name)
        for name in names:
            try:
                total += safe(Path(folder) / name).stat().st_size
            except FileNotFoundError:
                continue
    return total


def volume(drive):
    api = ctypes.windll.kernel32
    label, fs, guid = [ctypes.create_unicode_buffer(128) for _ in range(3)]
    serial = ctypes.c_ulong()
    if (api.GetVolumeNameForVolumeMountPointW(drive, guid, 128)
            and api.GetVolumeInformationW(drive, label, 128, ctypes.byref(serial),
                                          None, None, fs, 128)):
        return guid.value.lower().split('{')[-1].split('}')[0], serial.value, fs.value, label.value


def discover():
    if sys.platform != 'win32':
        return None
    for drive in os.listdrives():
        if ctypes.windll.kernel32.GetDriveTypeW(drive) in (2, 3) and volume(drive) == IDENTITY:
            base = safe(Path(drive) / 'FlightSimulator')
            if (base / 'calibration-results').is_dir():
                return base
    return None


def writable(root):
    safe(root)
    with tempfile.TemporaryFile(dir=root) as f:
        f.write(b'test')
        f.flush()
        os.fsync(f.fileno())


class Store:
    def __init__(self, mode=None, offline=False, *, home=HOME, detect=discover,
                 free=lambda p: shutil.disk_usage(p).free, probe=writable):
        self.home = safe(home)
        self.detect, self.free, self.probe = detect, free, probe
        self.offline = offline or os.getenv('FLIGHTSIM_OFFLINE') == '1'
        self.cfg = DEFAULTS.copy()
        cfg = safe(home / 'settings.json')
        if cfg.exists():
            data = json.loads(cfg.read_text(encoding='utf-8-sig'))
            if data.keys() - DEFAULTS.keys():
                raise ValueError('Unknown settings key')
            self.cfg.update(data)
        self.mode = (mode or os.getenv('FLIGHTSIM_STORAGE_MODE') or self.cfg['mode']).upper()
        if self.mode not in ('AUTO', 'LOCAL', 'EXTERNAL'):
            raise ValueError('Expected AUTO, LOCAL or EXTERNAL')
        for name in ['preferredGiB', 'minimumGiB', 'budgetGiB', 'externalGiB', 'cacheMiB']:
            if not 0 < self.cfg[name] < 100000:
                raise ValueError(name)
        if self.cfg['minimumGiB'] > self.cfg['preferredGiB']:
            raise ValueError('Preferred reserve below hard reserve')

    def init(self):
        for name in {*CATEGORIES.values(), 'pending-sync', 'manifests'}:
            safe(self.home / name).mkdir(parents=True, exist_ok=True)

    def external(self):
        if not self.offline:
            return self.detect()

    def require(self, root=None):
        found = self.external()
        if not found or (root and found != root):
            raise OSError('Registered Toshiba unavailable or changed')
        return found

    def guard(self, root, additional=0, *, used=None):
        if additional < 0:
            raise ValueError('Negative byte estimate')
        local = root == self.home
        if not local:
            self.require(root)
        remaining = self.free(self.home) - (additional if local else 0)
        if remaining < self.cfg['minimumGiB'] * GIB:
            raise OSError('Local hard reserve')
        if local:
            if used is None:
                used = usage(self.home)
            if used + additional > self.cfg['budgetGiB'] * GIB:
                raise OSError('Offline workspace budget')
        elif self.free(root) - additional < self.cfg['externalGiB'] * GIB:
            raise OSError('Toshiba reserve')
        return remaining < self.cfg['preferredGiB'] * GIB

    def choose(self, peak=0, reservations=None, *, preview=False):
        if not preview:
            self.init()
        reservations = reservations or {}
        if self.mode != 'LOCAL':
            try:
                ext = self.require()
                self.guard(ext, peak + reservations.get('EXTERNAL', 0))
                if not preview:
                    self.probe(ext)
                return ext
            except OSError:
                if self.mode == 'EXTERNAL':
                    raise
        if self.guard(self.home, peak + reservations.get('LOCAL', 0)):
            print('Warning: approaching preferred C: reserve', file=sys.stderr)
        return self.home

    def category(self, name, peak=0):
        if name == 'HistoricalEvidence':
            return evidence_root(store=self)
        if name in ('BaselineCache', 'SynchronisationLogs'):
            self.init()
            return self.home / CATEGORIES[name]
        return safe(self.choose(peak) / CATEGORIES[name])


def evidence_root(*, local=False, for_output=False, store=None):
    """Legacy reads can explicitly select a trusted staging directory."""
    s = store or Store()
    if for_output:
        if local:
            s.mode = 'LOCAL'
        return s.category('CalibrationResults')
    override = os.environ.get(VARIABLE)
    if local:
        return LOCAL
    if override:
        root = Path(override)
        if not root.is_absolute() or not root.is_dir():
            raise OSError(f'Invalid evidence override: {root}')
        if root.drive.lower() == 'd:' and (not s.external() or s.require().drive.lower() != 'd:'):
            raise OSError('Unexpected D: volume')
        return safe(root)
    if s.mode == 'LOCAL':
        return LOCAL
    ext = s.require() if s.mode == 'EXTERNAL' else s.external()
    return safe(ext / 'calibration-results') if ext else LOCAL


def indexed_archive(root, relative):
    """Resolve an exact index path, including nested archives with repeated names."""
    with (REPO / "docs/calibration/ARCHIVE_INDEX.csv").open(encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            path = Path(row["RelativePath"])
            if path.parts[0] == "build":
                path = path.relative_to("build", "calibration-results")
            elif path.parts[0] == "calibration-results":
                path = path.relative_to("calibration-results")
            if path != Path(relative):
                continue
            target = (root / path).resolve(strict=True)
            if not target.is_relative_to(root.resolve()) or target.stat().st_size != int(row["SizeBytes"]):
                raise ValueError(f"Unexpected archive path or size: {target}")
            with target.open("rb") as handle:
                digest = hashlib.file_digest(handle, "sha256").hexdigest()
            if digest != row["SHA256"].lower():
                raise ValueError(f"Archive SHA-256 mismatch: {target}")
            return target
    raise ValueError(f"Unindexed archive: {relative}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--local", action="store_true", help="Use retained C: evidence")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--output", action="store_true", help="Resolve the preferred output root")
    action.add_argument("--verify", metavar="RELATIVE_ZIP", help="Check an indexed ZIP before reading it")
    args = parser.parse_args()
    try:
        selected = evidence_root(local=args.local, for_output=args.output)
        print(indexed_archive(selected, args.verify) if args.verify else selected)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))