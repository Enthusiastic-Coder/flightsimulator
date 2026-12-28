"""Compare matched Airbus flare tests and verify their review archive."""

import argparse
import csv
import hashlib
import json
import math
from collections import Counter
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


def read(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def write(path, header, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def compare(before, after):
    def payload(folder):
        return {p.relative_to(folder): p for p in folder.rglob("*")
                if p.is_file() and p.suffix in (".csv", ".bin")}
    reference, revised = payload(before), payload(after)
    for path in sorted(reference.keys() | revised.keys()):
        if path not in reference or path not in revised:
            yield path.as_posix(), "Missing"
        else:
            yield path.as_posix(), "Identical" if digest(reference[path]) == digest(revised[path]) else "Different"


def summarize(samples, summary):
    first_main = float(summary["first_main_s"] or -1)
    touchdown = min(samples, key=lambda row: abs(float(row["seconds"])-first_main)) if first_main > 1 else None
    engaged = [row for row in samples if row["flare_mode"] == "Flare"]
    activation = engaged[0] if engaged else {}
    exits = [row for row in samples if row["flare_mode"] == "Go-around"]
    capture_count = sum(row["flare_mode"] == "Flare" and prev["flare_mode"] != "Flare"
                        for prev, row in zip(samples, samples[1:]))
    changed_trim = [abs(float(row["ths_actual_rate_degps"]))
                    for row in samples if float(row["flare_trim_hold"]) != 0]
    return (first_main, float(summary["first_nose_s"] or -1),
            float(touchdown["pitch_deg"]) if touchdown else "",
            float(touchdown["gamma_deg"]) if touchdown else "",
            float(touchdown["TAS_kt"]) * .514444 * math.sin(
                math.radians(float(touchdown["gamma_deg"]))) if touchdown else "",
            float(summary["climb_above_6m_s"] or -1), activation.get("seconds", ""), activation.get("flare_agl_m", ""),
            capture_count, exits[0]["seconds"] if exits else "", max(changed_trim, default=0),
            max(abs(float(row["elevator_actual_deg"])) for row in samples),
            sum(bool(float(row["flare_priority"])) for row in samples),
            samples[-1]["centre_agl_m"], samples[-1]["gamma_deg"])


def package(root):
    fixtures = {"A320_42800_Landing_On", "A320_62500_GoAroundAir_On",
                "A380_350000_Bounce_On", "A380_500000_GoAroundGround_On"}
    manifest = []
    omitted = []
    for path in sorted(root.rglob("*")):
        if not path.is_file() or path.name == "ArchiveManifest.json":
            continue
        relative = path.relative_to(root)
        intermediate=relative.parts[0] in ("Pilot","Repeat","TrimRegression")
        raw_or_fixture=len(relative.parts)>2 or path.suffix in (".bin",".json")
        unselected_bin=path.suffix==".bin" and path.stem not in fixtures
        unselected_metadata=path.name.endswith(".bin.json") and path.name[:-9] not in fixtures
        if ((intermediate and raw_or_fixture) or unselected_bin or unselected_metadata or
                path.suffix==".obj" or "settings" in relative.parts):
            omitted.append(relative.as_posix())
            continue
        manifest.append({"path": relative.as_posix(), "bytes": path.stat().st_size, "sha256": digest(path)})
    payload = (json.dumps({"entries": manifest, "omitted": omitted}, indent=2)+"\n").encode()
    (root/"ArchiveManifest.json").write_bytes(payload)
    archive = root.with_name(root.name+"_Review.zip")
    with ZipFile(archive,"w",ZIP_DEFLATED,compresslevel=5) as output:
        for entry in manifest:
            output.write(root/entry["path"],entry["path"])
        output.writestr("ArchiveManifest.json",payload)
    with ZipFile(archive) as output:
        if (output.testzip() or len(output.namelist()) != len(manifest)+1 or
                output.read("ArchiveManifest.json") != payload):
            raise RuntimeError("Review ZIP CRC, count or read-back failure")
        for entry in manifest:
            with output.open(entry["path"]) as stream:
                if (output.getinfo(entry["path"]).file_size != entry["bytes"] or
                        hashlib.file_digest(stream,"sha256").hexdigest() != entry["sha256"]):
                    raise RuntimeError(f"Review ZIP digest failure for {entry['path']}")
    return {"archive":str(archive), "bytes":archive.stat().st_size, "entries":len(manifest)+1, "verified":True}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    parser.add_argument("--prior-trim",type=Path,help="Accepted trim flight-phase batch directory")
    parser.add_argument("--zip",action="store_true")
    args=parser.parse_args()
    root=args.root.resolve()
    final=root/"Final"
    manifest={row["test"]:row for row in read(final/"PhaseSummary.csv")}
    keys=("first_main_s","first_nose_s","pitch_at_main_deg","gamma_at_main_deg","vertical_at_main_mps",
          "climb_above_6m_s","flare_capture_s","flare_capture_agl_m","flare_captures","go_around_mode_s",
          "max_ths_rate_while_flare_holds_degps","peak_abs_elevator_deg","protection_priority_samples",
          "final_agl_m","final_gamma_deg")
    rows=[]
    for name in manifest:
        if not name.endswith("_Off"):
            continue
        paired=(name,name.removesuffix("_Off")+"_On")
        row=[name.removesuffix("_Off")]
        for variant in paired:
            summary=manifest[variant]
            path=final/"Telemetry"/f"{variant}.csv"
            raw=read(path) if path.is_file() else []
            row.extend((summary["status"],*(summarize(raw,summary) if raw else ("",)*len(keys))))
        rows.append(row)
    write(root/"MatchedFlareComparison.csv",("case",*(f"{variant}_{key}" for variant in ("off","on")
                                                    for key in ("status",*keys))),rows)
    repeat=list(compare(final,root/"Repeat"))
    write(root/"Determinism.csv",("file","status"),repeat)
    stats={"status":dict(Counter(r["status"] for r in manifest.values())),
           "repeat":dict(Counter(r[1] for r in repeat))}
    if args.prior_trim:
        trim=list(compare(args.prior_trim,root/"TrimRegression"))
        write(root/"TrimRegressionComparison.csv",("file","status"),trim)
        stats["prior_trim"]=dict(Counter(r[1] for r in trim))
    print(json.dumps(stats,indent=2))
    if args.zip:
        print(json.dumps(package(root),indent=2))


if __name__ == "__main__":
    main()
