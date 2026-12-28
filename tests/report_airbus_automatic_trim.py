"""Summarise and package the deterministic Airbus automatic-trim runs."""

import argparse
import csv
import hashlib
import json
import math
import statistics
from collections import Counter
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


def read(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def write(path, fields, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(rows)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def compare(before, after):
    def files(folder):
        return {p.relative_to(folder): p for p in folder.rglob("*.csv")
                if p.name not in ("ControllerPerformance.csv", "GroundStepTiming.csv")}
    left, right = files(before), files(after)
    for name in sorted(left.keys() | right.keys()):
        status, maximum = "Missing", ""
        if name in left and name in right:
            if digest(left[name]) == digest(right[name]):
                status, maximum = "Identical", 0
            else:
                a, b = read(left[name]), read(right[name])
                status = "Reordered" if sorted(map(str, a)) == sorted(map(str, b)) else "Different"
                differences = []
                for x, y in zip(a, b):
                    for key in x.keys() & y.keys():
                        if x[key] != y[key]:
                            try:
                                delta = abs(float(x[key])-float(y[key]))
                                if math.isfinite(delta):
                                    differences.append(delta)
                            except (ValueError, TypeError):
                                pass
                maximum = max(differences, default=0)
        yield name.as_posix(), status, maximum


def summarize(path):
    samples = read(path)
    if not samples:
        return None

    def series(key):
        return [float(row[key]) for row in samples]

    time, elevator, ths, pitch = map(series, ("seconds", "elevator_actual_deg", "stabiliser_deg", "pitch_deg"))
    error = [a-b for a, b in zip(series("nz_demand"), series("nz_measured"))]
    final = next(i for i, t in enumerate(time) if t >= time[-1]-6)
    rates = [abs(b-a)/(tb-ta) for a, b, ta, tb in zip(ths, ths[1:], time, time[1:]) if tb > ta]
    last_outside = max((i for i, value in enumerate(ths) if abs(value-ths[-1]) > .1), default=-1)
    settling = time[last_outside+1] if time[-1]-time[last_outside+1] >= 5 else ""
    states = Counter(row["auto_status"] for row in samples)
    return {
        "test": path.stem, "seconds": time[-1], "elevator_peak_deg": max(map(abs, elevator)),
        "elevator_rms_deg": math.sqrt(statistics.mean(x*x for x in elevator)),
        "elevator_final_mean_abs_deg": statistics.mean(map(abs, elevator[final:])),
        "ths_initial_deg": ths[0], "ths_final_deg": ths[-1],
        "ths_max_actual_rate_degps": max(rates, default=0),
        "ths_max_command_rate_degps": max(map(abs, series("auto_ths_rate_degps"))),
        "ths_within_final_0p1deg_s": settling,
        "pitch_max_excursion_deg": max(abs(x-pitch[0]) for x in pitch),
        "load_tracking_rms_g": math.sqrt(statistics.mean(x*x for x in error)),
        "peak_nz_g": max(series("nz_measured")),
        "alpha_active_samples": sum(bool(int(r["flags"]) & 1) for r in samples),
        "nose_up_inhibited_samples": sum(series("auto_nose_up_blocked")),
        "manual_override_samples": sum(v for k, v in states.items() if k.startswith("Manual override")),
        "ground_inhibit_samples": states["Ground / low clearance"],
        "active_trim_samples": states["Trimming"],
        "maximum_abs_right_left_ths_deg": max(abs(a-b) for a, b in zip(ths, series("ths_actual_R_deg"))),
    }


def archive(root, files, review=False):
    name = "ReviewManifest.json" if review else "ArchiveManifest.json"
    relative = [p.relative_to(root).as_posix() for p in files]
    manifest = {
        "files": [{"name": rel, "bytes": p.stat().st_size, "sha256": digest(p)}
                  for p, rel in zip(files, relative)],
        "omitted": sorted(p.relative_to(root).as_posix() for p in root.rglob("*")
                          if p.is_file() and p not in files and p.name not in
                          ("ArchiveManifest.json", "ReviewManifest.json")),
    }
    (root/name).write_text(json.dumps(manifest, indent=2)+"\n", encoding="utf-8")
    output = root.with_name(root.name+("_Review.zip" if review else ".zip"))
    with ZipFile(output, "w", ZIP_DEFLATED, compresslevel=4) as result:
        for path, rel in zip(files, relative):
            result.write(path, rel)
        result.write(root/name, name)
    with ZipFile(output) as result:
        if result.testzip() or sorted(result.namelist()) != sorted(relative+[name]):
            raise RuntimeError(f"Archive integrity or entry check failed: {output}")
        if json.loads(result.read(name)) != manifest:
            raise RuntimeError(f"Manifest read-back differs: {output}")
        for entry in manifest["files"]:
            with result.open(entry["name"]) as stream:
                if (result.getinfo(entry["name"]).file_size != entry["bytes"] or
                        hashlib.file_digest(stream, "sha256").hexdigest() != entry["sha256"]):
                    raise RuntimeError(f"Archive mismatch: {entry['name']}")
    return {"path": str(output), "bytes": output.stat().st_size,
            "entries": len(relative)+1, "verified": True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--reference", type=Path, required=True,
                        help="Revised directory from the accepted Airbus Stage 1/alpha calibration")
    parser.add_argument("--pack", action="store_true")
    parser.add_argument("--pack-review", action="store_true", help="rebuild only the smaller review archive")
    args = parser.parse_args()
    root = args.root.resolve()
    summaries = [summarize(path) for path in sorted((root/"Revised"/"Telemetry").glob("*.csv"))]
    rows = {row["test"]: row for row in summaries if row}
    header = list(next(iter(rows.values())))
    write(root/"AutomaticTrimDynamicSummary.csv", header, (r.values() for r in rows.values()))
    manifest = read(root/"Revised"/"TestManifest.csv")
    statuses = {row["test"]: row["status"] for row in manifest}
    pairs = []
    for name, off in rows.items():
        on = rows.get(name.replace("_AutoOff", "_AutoOn"))
        if not name.endswith("_AutoOff") or on is None:
            continue
        before, after = (off["elevator_final_mean_abs_deg"], on["elevator_final_mean_abs_deg"])
        comparable = statuses[name] == statuses[on["test"]] == "Completed"
        pairs.append((name.removesuffix("_AutoOff"), statuses[name], statuses[on["test"]], before, after,
                      100*(before-after)/before if before >= .05 and comparable else "",
                      off["ths_final_deg"], on["ths_final_deg"], on["ths_within_final_0p1deg_s"],
                      on["pitch_max_excursion_deg"], on["load_tracking_rms_g"], on["ths_max_actual_rate_degps"]))
    write(root/"ElevatorUnloadingComparison.csv",
          ("test", "off_status", "on_status", "off_elevator_final_abs_deg", "on_elevator_final_abs_deg",
           "reduction_pct", "off_final_ths_deg", "on_final_ths_deg", "on_within_final_0p1deg_s",
           "on_pitch_excursion_deg", "on_load_tracking_rms_g", "on_max_ths_actual_degps"), pairs)
    write(root/"TrimSettlingComparison.csv",
          ("test", "status", "seconds", "initial_ths_deg", "final_ths_deg", "within_final_0p1deg_s"),
          ((name, statuses[name], row["seconds"], row["ths_initial_deg"], row["ths_final_deg"],
            row["ths_within_final_0p1deg_s"]) for name, row in rows.items()))
    for filename, match in {
        "ModeTransitionTests": ("Transition",), "ManualOverrideTests": ("Override",),
        "AlphaProtectionInteraction": ("AlphaRecovery", "ForcedLoad", "Sustained"),
        "GroundAirInterlockTests": ("GearCycle",), "MassCGSensitivity": ("AftCG", "Balanced"),
    }.items():
        write(root/(filename+".csv"), header, (row.values() for name, row in rows.items()
                                               if any(part in name for part in match)))
    write(root/"ReplayCompatibility.csv", ("test", "result"),
          ((r["test"], r["native_fixture"]) for r in manifest if r["native_fixture"]))
    datasets = {
        "DeterminismComparison": ("Revised", "Repeat"),
        "NormalModeDisabledRegression": (args.reference.resolve(), "Regression"),
        "BeforeRepeatSpotCheck": ("Before", args.reference.resolve()),
        "SR22Regression": ("sr22-equilibrium-followup-Before", "sr22-equilibrium-followup-Revised"),
        "SpoilerSchedulingRegression": ("airbus-spoiler-scheduling-Before", "airbus-spoiler-scheduling-Revised"),
        "GroundRegression": ("GroundBefore", "GroundRevised"),
    }
    counts = {"dynamic_status": dict(Counter(statuses.values()))}
    cross_aircraft = []
    for name, (before, after) in datasets.items():
        evidence = list(compare(root/before, root/after))
        write(root/(name+".csv"), ("file", "comparison", "max_abs_numerical_delta_mixed_units"), evidence)
        counts[name] = dict(Counter(row[1] for row in evidence))
        if name in ("GroundRegression", "SR22Regression", "SpoilerSchedulingRegression"):
            cross_aircraft.extend((name, *row) for row in evidence)
    write(root/"CrossAircraftRegression.csv", ("suite", "file", "comparison", "max_abs_numerical_delta_mixed_units"),
          cross_aircraft)
    direct = []
    for name in rows:
        if "_Direct_" not in name or not name.endswith("_AutoOff"):
            continue
        off = root/"Revised"/"Telemetry"/(name+".csv")
        on = off.with_name(off.name.replace("_AutoOff", "_AutoOn"))
        a, b = read(off), read(on)
        deviations = sum(any(x[k] != y[k] for k in x if not k.startswith("auto_")) for x, y in zip(a, b))
        direct.append((name, len(a), len(b), deviations))
    write(root/"DirectModeRegression.csv", ("test", "off_samples", "on_samples", "different_physics_rows"), direct)
    print(json.dumps(counts, indent=2), flush=True)
    if args.pack or args.pack_review:
        paths = sorted(p for p in root.rglob("*") if p.is_file() and p.suffix != ".obj" and p.name not in
                       ("ArchiveManifest.json", "ReviewManifest.json") and
                       not any(part.startswith(".flight-video-") for part in p.parts) and
                       (p.parent.name != "Telemetry" or not p.parts[-3].startswith(("PilotRun", "Pre")) or
                        any(tag in p.name for tag in ("TrimTransfer", "Override", "ForcedLoadDisturbance"))))
        unsuccessful = {r["test"] for r in manifest if r["status"] != "Completed"}
        ground_runs = ("GroundBefore", "GroundRevised")
        ground_evidence = {r["id"] for name in ground_runs for r in read(root/name/"TestManifest.csv")
                           if r["status"] != "Completed"}
        ground_evidence.update(("A380_Takeoff_500000_60Hz", "A380_Parked_500000_60Hz",
                                "A320_Parked_62500_60Hz", "SR22_Parked_1600_60Hz"))
        review = [p for p in paths if p.suffix not in (".bin", ".mp4", ".obj") and
                  (p.parent.name not in ground_runs or p.stem in ground_evidence or p.stem in
                   ("TestManifest", "GroundStepTiming", "GearGeometryAudit")) and
                  (p.parent.name != "Telemetry" or
                   (p.parts[-3] == "Revised" and (p.stem in unsuccessful or any(tag in p.name for tag in
                    ("TrimTransfer", "AlphaRecovery", "ForcedLoad", "Override", "Transition", "GearCycle")))))]
        review.extend(p for p in paths if p.suffix == ".bin" and "_BASE_B_" in p.name and p.parts[-3] == "Revised")
        archives = [archive(root, paths)] if args.pack else []
        archives.append(archive(root, sorted(set(review)), True))
        print(json.dumps(archives, indent=2))


if __name__ == "__main__":
    main()
