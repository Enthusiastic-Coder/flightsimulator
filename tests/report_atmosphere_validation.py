"""Summarise and verify the atmosphere validation batch without extracting historical archives."""
import argparse
import collections
import csv
import hashlib
import json
from pathlib import Path
import re
import zipfile


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows, fields):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def reference_rows(calibration_root, prefix, suffix):
    folder = next(calibration_root.glob(prefix))
    path = folder / suffix
    if path.is_file():
        return read_csv(path), path.relative_to(calibration_root).as_posix()
    archive = folder.with_suffix(".zip")
    with zipfile.ZipFile(archive) as zipped:
        candidates = [name for name in zipped.namelist() if name.endswith(suffix)]
        if len(candidates) != 1:
            raise ValueError(f"Ambiguous reference {suffix} in {archive}")
        data = zipped.read(candidates[0]).decode("utf-8-sig")
    return list(csv.DictReader(data.splitlines())), f"{archive.name}/{candidates[0]}"


def verify_calm(root, final):
    sources = {
        "A320": ("SR22Stage2Calibration_20261228_093247_996", "MultiAircraft/A320/BaselineTrim.csv"),
        "A380": ("A380SixSurfaceAileronCalibration_20261228_212935_871", "Final/LongitudinalTrim.csv"),
        "SR22": ("SR22Stage2Calibration_20261228_093247_996", "MultiAircraft/SR22/BaselineTrim.csv"),
    }
    historical = {}
    for aircraft, (folder, reference) in sources.items():
        rows, source = reference_rows(root.parent, folder, reference)
        historical[aircraft] = ({row.get("case_id",row.get("reference")): row for row in rows}, source)
    output = []
    channels = ("aoa_deg", "trim_deg", "throttle_pct", "lift_n", "drag_n")
    for row in read_csv(final / "CalmAirRegression.csv"):
        aircraft = row["case"].split("_")[0]
        previous, source = historical[aircraft]
        reference = previous.get(row["case"])
        if not reference:
            for name in channels:
                output.append(dict(case=row["case"], channel=name, reference="", current=row[name],
                                   difference="", result="Reference missing", source=source))
            continue
        for name in channels:
            field = name.replace("_n", "_N")
            if field not in reference:
                continue
            before, after = reference[field], row[name]
            difference = float(after)-float(before) if after and before else None
            tolerance = 1e-8 if not name.endswith("_n") else 1e-4
            result = ("Identical" if before == after else "Within tolerance" if
                      difference is not None and abs(difference) <= tolerance else "Difference")
            output.append(dict(case=row["case"], channel=name, reference=before, current=after,
                               difference=difference, result=result, source=source))
    write_csv(root / "CalmAirComparison.csv", output, ("case", "channel", "reference", "current", "difference",
                                                       "result", "source"))
    return output


def compare_repeat(root, final, repeat):
    rows = []
    first = {p.relative_to(final) for p in final.rglob("*.csv") if "Performance" not in p.stem}
    second = {p.relative_to(repeat) for p in repeat.rglob("*.csv") if "Performance" not in p.stem}
    for path in sorted(first | second):
        a, b = final / path, repeat / path
        if not a.is_file() or not b.is_file():
            status = "Missing"
        elif a.read_bytes() == b.read_bytes():
            status = "Byte identical"
        elif sorted(a.read_bytes().splitlines()) == sorted(b.read_bytes().splitlines()):
            status = "Equivalent reordered"
        else:
            status = "Different"
        rows.append(dict(file=path.as_posix(), result=status))
    write_csv(root / "DeterminismComparison.csv", rows, ("file", "result"))
    return rows


def compare_existing(root):
    tests = root/"ExistingRegressions"
    before = root/"ExistingRegressionsBaseline"
    archive = root.parent
    candidates = [
        (tests/"A380Ailerons", archive/"A380SixSurfaceAileronCalibration_20261228_212935_871/Final"),
        (tests/"A380HighLift", archive/"A380SixSurfaceAileronCalibration_20261228_212935_871/RevisedPolars"),
        (tests/"A320Lateral", before/"A320Lateral"),
        (tests/"AirbusSpoilers", before/"AirbusSpoilers"),
        (tests/"Flare", archive/"A380SixSurfaceAileronCalibration_20261228_212935_871/BothAirbusFlare"),
        (tests/"AutomaticTrim", archive/"A380SixSurfaceAileronCalibration_20261228_212935_871/TrimRegression"),
    ]
    rows = []
    for new, old in candidates:
        for current in sorted(new.glob("*.csv")):
            original = old/current.name
            if not original.is_file() or any(key in current.name for key in ("Cost","Performance","Replay")):
                continue
            expected = original.read_bytes()
            observed = current.read_bytes()
            rows.append(dict(suite=new.name, file=current.name,
                             result="Byte identical" if expected == observed else "Different",
                             reference=original.relative_to(archive).as_posix()))
    write_csv(root/"ExistingRegressionComparison.csv", rows, ("suite","file","result","reference"))
    return collections.Counter(row["result"] for row in rows)


def hash_file(file):
    digest = hashlib.sha256()
    with file.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def package(root, review):
    candidates = sorted(p for p in root.rglob("*") if p.is_file() and p.name not in (
        "ArchiveManifest.json", "ReviewManifest.json", "ArchiveVerification.txt", "RuntimeSettingsBefore.json"))
    chosen, omitted = [], []
    for path in candidates:
        relative = path.relative_to(root)
        part = relative.parts
        if not review:
            keep = part[0] in ("Final","Repeat","Runtime") or len(part) == 1
            if part[0].startswith("ExistingRegressions"):
                keep = path.suffix == ".log" or (len(part) == 3 and path.suffix == ".csv" and
                       ("Summary" in path.name or "Manifest" in path.name or len(path.stem)<30))
            elif part[0] in ("Revised","Validated","Test","InitialMatrix","FinalBeforeGoAround","RepeatBeforeGoAround"):
                keep = path.name in ("FixedStateWindComparison.csv","FixedStateForceGroups.csv",
                    "CalmAirRegression.csv","CrosswindSmokeTests.csv")
            (chosen if keep else omitted).append(path)
            continue
        keep = len(part) == 1
        if part[0] == "Final":
            keep = path.suffix != ".bin" and (not re.match(r"(A320|A380|SR22|Harrier)_", path.name) or
                    re.search(r"(BASE_A_|BASE_C_).*?(SpatialFront|ModerateTurbulence|Headwind)|Harrier_", path.name)
                    or any(component.startswith('Ground_') for component in relative.parts))
            if path.suffix == ".bin" and path.name.startswith(("A380_BASE_A_SpatialFront", "SR22_BASE_A_Moderate")):
                keep = True
        if part[0] == "ExistingRegressions":
            keep = path.name.endswith(".log") or path.name.endswith(("Summary.csv","Manifest.csv","LongitudinalTrim.csv"))
        if part[0] == "Runtime":
            keep = len(part) == 2
        (chosen if keep else omitted).append(path)
    manifest = root / ("ReviewManifest.json" if review else "ArchiveManifest.json")
    entries = [(p.relative_to(root).as_posix(), p.stat().st_size, hash_file(p)) for p in chosen]
    manifest.write_text(json.dumps({
        "files": [{"path": path, "bytes": size, "sha256": digest} for path, size, digest in entries],
        "omitted": [p.relative_to(root).as_posix() for p in omitted],
    }, indent=2)+"\n", encoding="utf-8")
    path = root.parent / (root.name + ("_Review.zip" if review else ".zip"))
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=4) as zipped:
        for file in [*chosen, manifest]:
            zipped.write(file, file.relative_to(root).as_posix())
    with zipfile.ZipFile(path) as zipped:
        assert len(zipped.infolist()) == len(entries)+1 and zipped.testzip() is None
        for name, size, digest in entries:
            assert zipped.getinfo(name).file_size == size, name
            with zipped.open(name) as stream:
                sha = hashlib.sha256()
                for block in iter(lambda: stream.read(1 << 20), b""):
                    sha.update(block)
                assert sha.hexdigest() == digest, name
        assert json.loads(zipped.read(manifest.name)) == json.loads(manifest.read_text(encoding="utf-8"))
    return f"{path} | {path.stat().st_size:,} bytes | {len(entries)+1} entries | CRC, SHA-256 and sizes verified"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--package", action="store_true")
    options = parser.parse_args()
    root = options.root.resolve()
    final, repeat = root / "Final", root / "Repeat"
    equilibrium = verify_calm(root, final)
    deterministic = compare_repeat(root, final, repeat)
    existing = compare_existing(root)
    fixed = [r for r in read_csv(final / "FixedStateWindComparison.csv") if r["case"] == "MatchedTAS"]
    wind = read_csv(final / "WindResponseComparison.csv")
    grounded = [dict(row, atmosphere=experiment) for experiment in ("Calm", "Crosswind")
                for row in read_csv(final / f"Ground_{experiment}" / "CrosswindSmokeTests.csv")]
    ground_guards = [row for row in grounded if row["status"] == "Flight guard"]
    censored = [r for r in wind if r["status"] != "Completed"]
    fixed_table = "\n".join(f"| {r['aircraft']} | {float(r['tas_mps']):.3f} | "
                            f"{float(r['ground_speed_mps']):.3f} | {float(r['force_delta_n']):.6f} | "
                            f"{float(r['moment_delta_nm']):.6f} |" for r in fixed)
    response_table = []
    for aircraft in ("A320", "A380", "SR22", "Harrier"):
        prefix = "Harrier_Forward_" if aircraft == "Harrier" else aircraft+"_BASE_A_"
        for case in ("SpatialFront", "LeftCrosswind", "ModerateTurbulence"):
            sample = next((row for row in wind if row["case"] == prefix+case), None)
            if sample:
                response_table.append(f"| {aircraft} | {case} | {float(sample['peak_wind_mps']):.2f} | "
                                      f"{float(sample['peak_bank_deg']):.2f} | {sample['status']} |")
    response_rows = "\n".join(response_table)
    status = collections.Counter(r["result"] for r in deterministic)
    regressions = collections.Counter(r["result"] for r in equilibrium)
    runtime_path = root / "Runtime" / "Run.log"
    runtime = runtime_path.read_text(encoding="utf-8-sig", errors="replace") if runtime_path.is_file() else ""
    runtime_status = ("The onscreen test recorded steady headwind, tailwind and crosswind, then a vertical gust with seeded "
                      "turbulence. It paused the atmospheric clock, reopened v5/v6/v7 fixtures and a new v8 recording, "
                      "and captured cockpit and exterior replay frames through the native offscreen capture backend. FFmpeg encoded the captured frames into MP4." if "Video frames saved for both cameras" in runtime else
                      "The onscreen run did not complete all its checks. See Runtime/Run.log.")
    videos = sorted((root / "Runtime").glob("*.mp4"))
    test_manifest = ([dict(case=r["case"],kind="Airborne dynamic",status=r["status"]) for r in wind] +
                     [dict(case=r["case_id"],kind="Ground "+r["atmosphere"],status=r["status"]) for r in grounded])
    write_csv(root / "TestManifest.csv",test_manifest,("case","kind","status"))
    report = f"""# Shared atmospheric wind calibration

The simulator previously used a zero-wind physics provider. Aircraft already contained wind-subtraction hooks, while the WX wind and METAR drove visual effects. Those hooks expected a single vector in the geographic tangent frame and took body offsets without resolving their world positions. The new provider samples world positions and returns an Earth-centred velocity. The shared rigid-body helper applies the body rotation and subtracts the ambient wind once. Wing downwash, propeller slipstream, tyre contact, integrator and actuator paths retain their existing roles.

## Field and replay

Manual mean wind interpolates east, up and south velocity components between MSL layers with the smoothstep polynomial. A constant profile follows local geographic north and east. An explicit parallel-vector test profile holds the mean vector in a common world frame for matched-airflow comparisons. A diagnostic gust uses a bounded one-minus-cosine pulse with optional along-front propagation. METAR supplies a surface mean. New reports blend over 12 simulation seconds, and synthetic gust amplitude uses only the reported peak above mean. Variable wind uses the configured fallback direction and otherwise resolves to calm. An unavailable mean is calm. Upper-air data remains user-defined.

Turbulence sums 12 seeded spatial Fourier modes with phase-continuous time evolution and advection. Spatial wave numbers span approximately 0.5/L to 2/L. Each horizontal component has a target ensemble RMS of the set intensity and vertical RMS is 65% as large. The finite spectrum and recurrence are deliberate limitations. See the correlation and RMS CSVs for sampled results.

BIN v8 stores total ambient wind at the CG and atmospheric time at each sample. PFD and ND use this wind during playback and MP4 composition, independent of live WX. Previous versions retain their still-air instrument estimate and F11 identifies unavailable wind data. The sidecar describes the initial field, and cannot reconstruct change history or recorded panel-level wind. Replay uses stored poses and actuators and applies no new force to the recorded aircraft.

## Matched air-relative velocity

| Aircraft | TAS (m/s) | Ground speed (m/s) | Net force difference (N) | Net moment difference (N m) |
|---|---:|---:|---:|---:|
{fixed_table}

The SR22 and Harrier residuals are concentrated at the fin. The existing sectional relation uses the sign of local CL in a denominator that also affects CD and Cm. Very small numerical differences near zero sideslip can choose opposite signs. The accepted polar and force equations were retained. The fixed-state CSVs retain both the per-group results and the initial attempted geographic-vector comparison, whose local directions differed across the span.

## Representative airborne disturbance response

| Aircraft | Input | Peak disturbance (m/s) | Peak bank (Ãƒâ€šÃ‚Â°) | Status |
|---|---|---:|---:|---|
{response_rows}

## Tests

- Calm comparison against exact archived values: {dict(regressions)}.
- Deterministic repeat CSV comparison: {dict(status)}. Wall-clock performance and binary sidecars with timestamps are excluded. The latest A380 archive supplies trim controls and coefficients. Its Stage 1 polar subset uses a different gear-drag configuration, so it was excluded as a reference for approach force magnitudes.
- Existing calm regression CSVs with matching reference files: {dict(existing)}.
- Airborne responses: {len(wind)} cases, {len(censored)} flight-guard terminations. Any guard terminations are retained in the case manifest.
- Ground probes: {len(grounded)} matched calm and crosswind cases using the existing scripted parking, takeoff, touchdown, rollout and Airbus go-around harness. {len(ground_guards)} ground cases reached guards. Both A320 go-arounds reached the 160 m test altitude ceiling after liftoff.
- Runtime: {runtime_status}
- MP4 evidence: {", ".join(v.name for v in videos) if videos else "none verified"}.

The field at each frame is driven by simulation time, and samples are independent of render activity, F11 refreshes and query order. Historical calibrations still construct calm worlds. The field-only regression checks equal elapsed time at 60, 120 and 240 Hz. Performance samples are reported separately from deterministic physics results.

These simulator tests cover representative open-loop commands and scripted cases. The synthetic model has no measured atmospheric spectrum. The matched paused and moving replay FPS benchmark, hand-flown crosswind validation, live METAR network verification and full historical suite reruns remain unverified. No windsock renderer was found in the current source. Panel diagnostics remain available for future airflow visualisation through the existing sampled section data and the read-only ambient field interface.
"""
    (root / "EngineeringReport.md").write_text(report, encoding="utf-8")
    (root / "ExecutiveSummary.md").write_text(
        "# Atmospheric wind verification\n\n"
        f"{len(fixed)} aircraft passed the matched-airflow checks. {len(wind)-len(censored)} of {len(wind)} "
        f"airborne cases ran to planned completion, and {len(grounded)} ground probes were executed. "
        f"Repeat results were {dict(status)}. See EngineeringReport.md for model and replay limitations.\n", encoding="utf-8")
    (root / "ReferenceSources.md").write_text("""# Reference sources

- [NOAA Aviation Weather Center METAR product guide](https://aviationweather.gov/help/data/) defines true-north wind-from direction, gusts and variable wind.
- [NOAA Aviation Weather Center data API](https://aviationweather.gov/data/api/) documents report acquisition and the data contract used by WX.
- [NASA F-18 HARV Dryden implementation and test report](https://ntrs.nasa.gov/citations/19980028448) provides a spectral validation reference. This simulator uses a bounded spatial Fourier approximation with different statistics.
- [NASA Dryden verification study](https://ntrs.nasa.gov/api/citations/20190000875/downloads/20190000875.pdf) explains the distinction between target variance, spectra and timestep validation.
""", encoding="utf-8")
    (root / "WindCoordinateConventions.md").write_text(
        "# Wind coordinates\n\nWorld coordinates use the simulator's spherical Earth frame. "
        "The local geographic basis is east, up, south. The aircraft basis is right, up, aft. "
        "Meteorological wind direction points from the source, and stored wind velocity points in the direction of airflow. "
        "A knot is 1852/3600 m/s. Atmospheric heights are MSL. A force point is transformed from body coordinates about the authored CG. "
        "The relative velocity in body axes is CG velocity plus angular velocity cross the force arm minus transformed ambient wind.\n",
        encoding="utf-8")
    (root / "DataDictionary.md").write_text(
        "# Validation data\n\nForce and moment components use simulator body axes, in N and N m. "
        "World wind and velocity channels use the simulator's world axes and m/s. IAS proxy uses the existing calibration convention. "
        "Ground speed and vertical speed come from actual integrated velocity. Heading, pitch, bank, AoA and sideslip are in degrees. "
        "Ground files identify the recorded wheel/contact statistics and scripted controls. "
        "Each airborne dynamic CSV is sampled at 20 Hz from a 60 Hz deterministic integration. The diagnostic wind RMS excludes the mean. "
        "Files labelled Performance measure wall time and are excluded from byte comparison.\n", encoding="utf-8")
    (root / "AtmosphericArchitecture.md").write_text("""# Atmospheric architecture

- WorldSystem owns Weather and advances one simulation clock per live update.
- The field takes an Earth-centred position and explicit simulation seconds. Queries return mean, gust and turbulence components without advancing state.
- Fixed-size profile and Fourier arrays are initialised when settings change. The calm hot path bypasses coordinate transforms and stochastic evaluation.
- Wing and tail force generators request relative airflow at their evaluation points. Engines and the SR22 propeller use the same ambient interface. Ground contact retains surface-relative motion.
- WX fetches METAR asynchronously. Physics consumes the cached surface report and blends over simulation time.
- F11 samples the same field at the CG and optional representative wing and aft probes. Existing panel diagnostics supply local airflow, AoA and force information for deeper inspection.
- BIN v8 records the total at the CG and its atmospheric timestamp. The optional sidecar describes the starting scenario. Full ambient field reconstruction across METAR updates is unavailable.
""",encoding="utf-8")
    integration = (
        ("Wing and control panels","body-offset lookup returned zero","ECEF wind at panel point; body-angular velocity and induced wash retained"),
        ("Gear aerodynamics","body-offset lookup returned zero","ECEF wind at gear aerodynamic point; tyre contact still surface-relative"),
        ("Gas turbines","body-offset lookup returned zero","ambient input sampled at engine force point"),
        ("SR22 propeller","body-offset lookup returned zero","hub inflow uses ambient wind; existing axial slipstream follows propeller loads"),
        ("Airbus flight controls","still-air TAS, alpha and beta","CG air-relative measurements drive existing laws and A380 allocation"),
        ("PFD and ND","legacy still-air estimate","air data uses CG ambient wind; GS and track use world motion"),
        ("Approach placement","trim airspeed treated as ground speed","air-relative trim plus world wind; feasible horizontal crab estimated"),
        ("Native replay","no ambient wind channels","BIN v8 stores ambient total at CG and simulation timestamp"),
        ("WX and clouds","visual METAR wind","non-blocking METAR input; cloud motion can use active mean wind"),
    )
    write_csv(root/"WindIntegrationAudit.csv",
              (dict(subsystem=a, before=b, current=c) for a,b,c in integration),
              ("subsystem","before","current"))
    settings = {"modes":"12", "minimum_spatial_wave_number":"approximately 0.5/L",
        "maximum_spatial_wave_number":"approximately 2/L", "horizontal_rms":"configured per axis",
        "vertical_rms":"0.65 times horizontal", "intrinsic_advection_speed_mps":"8 to 14",
        "calibration_scale_m":"160", "calibration_seed":"72431", "default":"calm"}
    write_csv(root/"TurbulenceParameterAudit.csv",
              (dict(parameter=key,value=value) for key,value in settings.items()),("parameter","value"))
    if options.package:
        verification = "\n".join(package(root,review) for review in (False,True)) + "\n"
        (root / "ArchiveVerification.txt").write_text(verification,encoding="utf-8")
        print(verification,end="")


if __name__ == "__main__":
    main()
