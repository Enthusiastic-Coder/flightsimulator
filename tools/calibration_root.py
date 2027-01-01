"""Select FlightSimulator evidence for engineering tools only. No simulator dependency."""
import argparse
import csv
import ctypes
import hashlib
import os
from pathlib import Path
import shutil
import sys

REPO = Path(__file__).resolve().parents[1]
LOCAL = REPO / "build" / "calibration-results"
EXTERNAL = Path("D:/FlightSimulator/calibration-results")
VARIABLE = "FLIGHTSIM_CALIBRATION_ROOT"


def toshiba_available():
    if sys.platform != "win32":
        return False
    label = ctypes.create_unicode_buffer(128)
    fs = ctypes.create_unicode_buffer(128)
    serial = ctypes.c_ulong()
    ok = ctypes.windll.kernel32.GetVolumeInformationW(
        "D:\\", label, len(label), ctypes.byref(serial), None, None, fs, len(fs)
    )
    return bool(ok and label.value == "TOSHIBA EXT" and fs.value == "NTFS"
                and serial.value == 314757703 and EXTERNAL.is_dir())


def evidence_root(*, local=False, for_output=False):
    """Read fallback is local. An explicit missing override always fails closed."""
    override = os.environ.get(VARIABLE)
    if local:
        root = LOCAL
    elif override:
        root = Path(override)
    elif toshiba_available():
        root = EXTERNAL
    elif for_output:
        raise OSError("Expected Toshiba drive unavailable. Defer large outputs.")
    else:
        root = LOCAL
    if not root.is_absolute() or not root.is_dir():
        raise OSError(f"Evidence root must be an existing absolute directory: {root}")
    if root.drive.lower() == "d:" and not toshiba_available():
        raise OSError("Unexpected D: volume")
    if for_output:
        if root.resolve().drive.lower() == "c:":
            raise OSError("Large calibration output on C: is disabled")
        if shutil.disk_usage(root).free <= 20 * 2**30 or shutil.disk_usage(REPO).free <= 3 * 2**30:
            raise OSError("Insufficient calibration reserve")
    return root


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
    action.add_argument("--output", action="store_true", help="Check reserves before planning a new batch")
    action.add_argument("--verify", metavar="RELATIVE_ZIP", help="Check an indexed ZIP before reading it")
    args = parser.parse_args()
    try:
        selected = evidence_root(local=args.local, for_output=args.output)
        print(indexed_archive(selected, args.verify) if args.verify else selected)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
