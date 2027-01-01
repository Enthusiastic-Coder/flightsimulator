"""Restore a historical run or selected file from a migration manifest into fresh space."""
import argparse
import csv
import gzip
import hashlib
from pathlib import Path
import os
import shutil
import zipfile

from calibration_root import evidence_root, LOCAL


def relative(name):
    value = Path(name)
    if value.anchor or ":" in name or ".." in value.parts or not value.parts:
        raise ValueError(f"Unsafe relative path {name}")
    return value


def target(base, name):
    path = base / relative(name)
    if not path.resolve().is_relative_to(base):
        raise ValueError(f"Path leaves root {base}")
    return path


def restore(manifest, root, destination, selection, local):
    root = root.resolve(strict=True)
    base = destination.resolve(strict=True)
    with gzip.open(manifest, "rt", encoding="utf-8", newline="") as file:
        items = [
            r for r in csv.DictReader(file)
            if Path(r["relative"]).is_relative_to(relative(selection))
        ]
    if not items:
        raise ValueError("No historical path matched")
    required = sum(int(r["bytes"]) for r in items)
    reserve = 3 if base.drive.lower() == "c:" else 20
    if shutil.disk_usage(base).free <= required + reserve * 2**30:
        raise OSError("Insufficient free space for the whole selection")
    for row in items:
        dest = target(base, row["relative"])
        if dest.exists() or dest.is_symlink():
            raise FileExistsError(dest)
    checked = set()
    for row in items:
        name = row["relative"]
        dest = target(base, name)
        dest.parent.mkdir(parents=True, exist_ok=True)
        prefix = "local" if local or not row["externalPath"] else "external"
        source = target(LOCAL.resolve() if prefix == "local" else root, row[prefix + "Path"])
        member = row[prefix + "Member"]
        if member and source not in checked:
            with source.open("rb") as file:
                if hashlib.file_digest(file, "sha256").hexdigest() != row[prefix + "SHA256"]:
                    raise ValueError(f"Archive changed: {source}")
            checked.add(source)
        if shutil.disk_usage(base).free <= int(row["bytes"]) + reserve * 2**30:
            raise OSError("Restore would cross the reserve")
        if member:
            with zipfile.ZipFile(source) as archive, archive.open(member) as src, dest.open("xb") as out:
                shutil.copyfileobj(src, out, 1024**2)
        else:
            with source.open("rb") as src, dest.open("xb") as out:
                shutil.copyfileobj(src, out, 1024**2)
        with dest.open("rb") as file:
            if dest.stat().st_size != int(row["bytes"]) or hashlib.file_digest(file, "sha256").hexdigest() != row["sha256"]:
                raise ValueError(f"Unverified output, do not use: {dest}")
        os.utime(dest, ns=(int(row["access"]), int(row["modified"])))
    print(f"Restored and verified {len(items)} files, {required} bytes")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("selection", help="Original file or subdirectory relative to calibration-results")
    parser.add_argument("destination", type=Path, help="Existing fresh directory, no overwrite")
    parser.add_argument("--local", action="store_true", help="Restore from retained C: evidence")
    options = parser.parse_args()
    selected = evidence_root(local=options.local)
    restore(options.manifest, selected, options.destination, options.selection,
            options.local or selected.resolve() == LOCAL.resolve())
