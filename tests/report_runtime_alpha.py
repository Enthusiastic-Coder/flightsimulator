"""Report the Windows runtime and Airbus alpha calibration evidence."""

import argparse
from collections import Counter
import csv
import io
import json
from pathlib import Path
import zipfile

from derive_airbus_alpha_schedule import read_sweep
from report_airbus_fbw_refinement import compare_repeat, excluded, numeric, numeric_equivalence, read, write


def counts(rows):
    return dict(Counter(row["status"] for row in rows if row.get("status")))


def log_text(path):
    data = path.read_bytes()
    if data.startswith((b"\xff\xfe", b"\xfe\xff")):
        return data.decode("utf-16")
    return data.decode("utf-8-sig", errors="replace")


def per_run(root, names):
    output = []
    selected = {}
    for name in names:
        path = root / name
        manifest = {r["test"]: r for r in read(path / "TestManifest.csv") if r["test"]}
        for test, row in manifest.items():
            if not any(tag in test for tag in ("Alpha", "LowEnergyRecovery", "ForcedLoadDisturbance", "LoadFactor")):
                continue
            trace = path / "Telemetry" / (test + ".csv")
            if not trace.exists():
                continue
            data = read(trace)
            if not data:
                continue
            active = [r for r in data if int(numeric(r, "flags")) & 1]
            first, last = data[0], data[-1]
            crossing = [r for r in data if numeric(r, "alpha_threshold_crossed")]
            minima = min(numeric(r, "alpha_max_deg") - numeric(r, "alpha_deg") for r in data
                         if numeric(r, "alpha_max_deg") > numeric(r, "alpha_prot_deg")) if any(
                numeric(r, "alpha_max_deg") > numeric(r, "alpha_prot_deg") for r in data) else ""
            output.append(dict(run=name, test=test, status=row["status"], termination=row["detail"],
                initial_alpha_deg=numeric(first, "alpha_deg"), peak_alpha_deg=row["peak_alpha_deg"],
                final_alpha_deg=numeric(last, "alpha_deg"), initial_tas_mps=numeric(first,"tas_mps"),
                alpha_crossings=len(crossing), active_samples=len(active),
                first_active_s=numeric(active[0], "seconds") if active else "",
                first_crossing_s=numeric(crossing[0], "seconds") if crossing else "",
                minimum_margin_to_alpha_max_deg=minima, peak_nz_g=row["peak_nz_g"],
                max_bank_deg=row["peak_bank_deg"], final_bank_deg=numeric(last,"bank_deg"),
                altitude_loss_m=max(0.,numeric(first, "altitude_m")-numeric(last,"altitude_m")),
                tas_loss_mps=numeric(first, "tas_mps")-numeric(last,"tas_mps"),
                elevator_min_deg=min(numeric(r,"elevator_actual_deg") for r in data),
                elevator_max_deg=max(numeric(r,"elevator_actual_deg") for r in data),
                first_active_nose_down_margin_deg=(35-numeric(active[0],"elevator_actual_deg")) if active else "",
                max_stabiliser_change_deg=max(abs(numeric(r,"stabiliser_deg")-numeric(first,"stabiliser_deg")) for r in data)))
        selected[name] = manifest
    return output, selected


def archives(root):
    paths = sorted(p for p in root.rglob("*") if p.is_file() and p.name not in {"ArchiveManifest.json", "ReviewManifest.json", "ArchiveVerification.json", "ArchiveProgress.log", "ReportStatisticsFinal.json", "ArchiveErrors.log"})
    full = {p.relative_to(root).as_posix(): p for p in paths}
    review = {}
    for name, path in full.items():
        raw = "/Telemetry/" in name or (name.count("/") > 1 and path.stat().st_size > 200_000)
        if raw and not (path.suffix.lower() == ".bin" or "ForcedLoadDisturbance" in name or
                        ("BASE_C_CLEARANCE" in name and any(tag in name for tag in
                         ("Alpha", "LowEnergyRecovery")))):
            continue
        if name.startswith(("RepeatGrid/", "Sweep/")) or path.stat().st_size > 28_000_000:
            continue
        if "/Telemetry/" in name and name.startswith("Repeat/"):
            continue
        if path.suffix.lower() == ".bin" and not ("AlphaForwardRecovery" in name and name.startswith("Revised/")):
            continue
        review[name] = path
    results = []
    for entries, suffix, manifest_name in ((full, "", "ArchiveManifest.json"), (review, "_Review", "ReviewManifest.json")):
        manifest = {"entries": {n: p.stat().st_size for n, p in entries.items()},
                    "omitted_from_review": sorted(set(full).difference(entries))}
        manifest_path = root / manifest_name
        manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        destination = root.with_name(root.name + suffix + ".zip")
        pending = destination.with_suffix(".zip.tmp")
        with zipfile.ZipFile(pending, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=4, allowZip64=True) as archive:
            for name, path in entries.items():
                archive.write(path, name)
            archive.write(manifest_path, manifest_name)
        with zipfile.ZipFile(pending) as archive:
            if archive.testzip() is not None:
                raise RuntimeError(f"CRC failed for {pending}")
            restored = json.loads(archive.read(manifest_name))
            observed = {item.filename: item.file_size for item in archive.infolist() if item.filename != manifest_name}
            if restored != manifest or observed != manifest["entries"]:
                raise RuntimeError(f"Manifest failed for {pending}")
            if "EngineeringReport.md" not in observed or not any("/Telemetry/" in name for name in observed):
                raise RuntimeError(f"Missing required report or telemetry in {pending}")
        pending.replace(destination)
        results.append(dict(path=str(destination), bytes=destination.stat().st_size, entries=len(entries)+1,
                            integrity="all entry CRCs, sizes and manifest checked"))
        print(json.dumps(results[-1]), flush=True)
    return results


def direct_regressions(root, archive):
    aliases = {"Ground": "GroundPhysics", "Scheduling": "SpoilerScheduling",
               "SR22": "SR22", "Mass": "MassProperties"}
    output = []
    with zipfile.ZipFile(archive) as baseline:
        for entry in baseline.infolist():
            if not entry.filename.startswith("Direct/") or not entry.filename.endswith(".csv"):
                continue
            components = entry.filename.split("/", 2)
            group = components[1] if len(components) == 3 else ""
            name = components[-1]
            candidate = root / aliases[group] / name if group in aliases else root / entry.filename
            changes, maximum = "", ""
            if excluded(name):
                status = "Excluded wall clock or metadata"
            elif not candidate.exists():
                status = "Missing"
            else:
                with baseline.open(entry) as a, candidate.open("rb") as b:
                    while True:
                        before, after = a.read(1024 * 1024), b.read(1024 * 1024)
                        if before != after or not before:
                            break
                    same = before == after
                if same:
                    status, changes, maximum = "Byte identical", 0, 0.
                else:
                    with io.TextIOWrapper(baseline.open(entry), encoding="utf-8-sig", newline="") as a, \
                         candidate.open(encoding="utf-8-sig", newline="") as b:
                        status, changes, maximum = numeric_equivalence(a, b)
            output.append(dict(file=entry.filename,status=status,changed_fields=changes,max_abs_difference=maximum))
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--archive", action="store_true")
    args = parser.parse_args()
    p = args.root.resolve()
    original = read(p/"Original/AlphaThresholdAudit.csv")
    revised = read(p/"Revised/AlphaThresholdAudit.csv")
    write(p/"OriginalAlphaThresholds.csv", original)
    write(p/"RevisedAlphaThresholds.csv", revised)
    old = {r["reference"]: r for r in original}
    audit = []
    for r in revised:
        first = old[r["reference"]]
        audit.append(dict(reference=r["reference"], mach=r["mach"], body_peak_deg=r["sampled_peak_body_deg"],
            old_prot_deg=first["alpha_prot_body_deg"], old_max_deg=first["alpha_max_body_deg"],
            new_prot_deg=r["alpha_prot_body_deg"], new_max_deg=r["alpha_max_body_deg"],
            section_min_deg=r["wing_section_alpha_min_deg"], section_max_deg=r["wing_section_alpha_max_deg"],
            new_prot_margin_deg=numeric(r,"sampled_peak_body_deg")-numeric(r,"alpha_prot_body_deg"),
            new_max_margin_deg=numeric(r,"sampled_peak_body_deg")-numeric(r,"alpha_max_body_deg")))
    write(p/"AlphaReferenceConventionAudit.csv", audit)
    grid = read_sweep(p/"Grid/AlphaThresholdSweep.csv")
    write(p/"AlphaConfigurationTransition.csv", [
        dict(aircraft=k[0],mach=k[1],flap_deg=k[2],slat_deg=k[3],zero_lift_deg=v[0],
             alpha_prot_deg=v[1],alpha_max_deg=v[2],sampled_peak_deg=v[3]) for k,v in sorted(grid.items())])
    per_test, manifests = per_run(p, ("Original", "Revised"))
    write(p/"AlphaProtectionActivation.csv", per_test)
    write(p/"AlphaRecoveryTests.csv", [r for r in per_test if "Recovery" in r["test"] or "AboveMax" in r["test"]])
    write(p/"ProtectionPriorityTests.csv", [r for r in per_test if "BankPriority" in r["test"] or "Disturbance" in r["test"]])
    write(p/"LoadDisturbanceRegression.csv", [r for r in per_test if "Disturbance" in r["test"] or "LoadFactor" in r["test"]])
    original_by_test = {r["test"]: r for r in per_test if r["run"] == "Original"}
    revised_by_test = {r["test"]: r for r in per_test if r["run"] == "Revised"}
    pair = []
    for name,on in revised_by_test.items():
        if not name.endswith("_On"):
            continue
        off = revised_by_test[name.removesuffix("_On")+"_Off"]
        previous = original_by_test.get(name,{})
        pair.append(dict(test=name,original_peak_alpha_deg=previous.get("peak_alpha_deg",""),
            original_initial_alpha_deg=previous.get("initial_alpha_deg",""),
            revised_initial_alpha_deg=on["initial_alpha_deg"],revised_peak_alpha_deg=on["peak_alpha_deg"],
            disabled_peak_alpha_deg=off["peak_alpha_deg"],revised_final_alpha_deg=on["final_alpha_deg"],
            disabled_final_alpha_deg=off["final_alpha_deg"],revised_active_samples=on["active_samples"],
            disabled_active_samples=off["active_samples"],revised_status=on["status"],disabled_status=off["status"]))
    write(p/"AlphaProtectionComparison.csv", pair)
    repeat, _ = compare_repeat(p,p/"Revised",p/"Repeat")
    repeat_grid, _ = compare_repeat(p,p/"Grid",p/"RepeatGrid")
    write(p/"DeterminismComparison.csv", repeat+repeat_grid)
    direct = direct_regressions(p, p.parent/"AirbusFlyByWireCalibration_20261228_143524_720.zip")
    write(p/"DirectControlRegression.csv", direct)
    write(p/"SpoilerSchedulingRegression.csv", [r for r in direct if "/Scheduling/" in r["file"]])
    write(p/"GroundPhysicsRegression.csv", [r for r in direct if "/Ground/" in r["file"]])
    write(p/"OtherAircraftRegression.csv", [r for r in direct if "/SR22/" in r["file"] or "Harrier" in r["file"]])
    write(p/"NormalFlightRegression.csv", [dict(test=k,original_status=v["status"], revised_status=manifests["Revised"][k]["status"],
          original_peak_nz_g=v["peak_nz_g"],revised_peak_nz_g=manifests["Revised"][k]["peak_nz_g"])
          for k,v in manifests["Original"].items() if "_Normal_" in k and k in manifests["Revised"]])
    write(p/"TestManifest.csv", [dict(run=run,**row) for run,manifest in manifests.items() for row in manifest.values()])
    approaches = []
    columns = ("airport","aircraft","route","runway_enum","law","position_error_m","speed_mps","angular_rate_radps","other_aircraft_unchanged","pass")
    for airport in ("EGLL","LXGB"):
        for stage in ("Approach","FinalApproach"):
            source = p/f"{stage}-{airport}.stdout.log"
            if source.exists():
                for line in log_text(source).splitlines():
                    if line.startswith(airport+","):
                        approaches.append(dict(stage=stage, **dict(zip(columns,next(csv.reader([line]))))))
    write(p/"ApproachResetValidation.csv", approaches)
    print(json.dumps(dict(dynamic={n: counts(m.values()) for n,m in manifests.items()},
                         determinism=counts(repeat+repeat_grid),direct=counts(direct),grid_nodes=len(grid),
                         shutdowns=len(read(p/"RepeatedShutdownTests.csv")),
                         approaches=dict(Counter((r["stage"]+":"+r["pass"]) for r in approaches))),indent=2))
    if args.archive:
        (p/"ArchiveVerification.json").write_text(json.dumps(archives(p),indent=2),encoding="utf-8")


if __name__ == "__main__":
    main()
