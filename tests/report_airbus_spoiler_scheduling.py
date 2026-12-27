"""Compare scheduling runs to the accepted calibration and package local results."""

import argparse
from collections import Counter
import csv
import filecmp
import io
import json
from pathlib import Path
import re
import subprocess
from zipfile import ZIP_DEFLATED, ZipFile

from report_airbus_spoiler_calibration import exact_comparison, verified_archive
from report_aerodynamic_validation import read, write


AIRCRAFT = ("A320", "A380")
BASELINE = "AirbusSpoilerCalibration_20261227_215532_907.zip"
EXCLUDE = {"SolverCost.csv", "PerformanceComparison.csv", "SpoilerEvaluationCost.csv"}


def comparison(archive, entry, actual):
    data = archive.read(entry)
    if data == actual.read_bytes():
        return "Byte identical", 0, 0
    return exact_comparison(list(csv.DictReader(io.StringIO(data.decode("utf-8-sig")))), read(actual))


def regressions(out):
    aggregate = []
    with ZipFile(out.parent / BASELINE) as archive:
        for a in AIRCRAFT:
            subfolder = "Revised/" if a == "A380" else ""
            root = f"Revised/{a}-Longitudinal/"
            actual = out / f"{a}-Longitudinal"
            matrix = []
            for table in ("ApproachMatrix", "BaselineTrim", "OtherAircraftRuns",
                          "HighLiftGearUpPolars", "HighLiftGearUpPolars_Cruise"):
                member = root + subfolder + table + ".csv"
                if member not in archive.namelist():
                    member = root + table + ".csv"
                if member not in archive.namelist():
                    continue
                filename = actual / member.removeprefix(root)
                compared = comparison(archive, member, filename)
                aggregate.append((a, table, *compared))
                if table == "ApproachMatrix":
                    previous = list(csv.DictReader(io.StringIO(archive.read(member).decode("utf-8-sig"))))
                    current = read(filename)
                    assert len(previous) == len(current) == (90 if a == "A320" else 96)
                    for x, y in zip(previous, current):
                        assert x["case_id"] == y["case_id"]
                        matrix.append((x["case_id"], x["status"], y["status"], *exact_comparison([x], [y])))
            write(out / f"{a}ApproachMatrixRegression.csv",
                  ("case_id", "before_status", "after_status", "comparison", "changed_fields", "max_numeric_delta"), matrix)
            for name in ("AerodynamicSweeps", "LateralReferenceTrim", "LateralTrimResults",
                         "LateralStabilityDerivatives", "AileronNeutralReturn", "WingForceSymmetry",
                         "DynamicTestSummary", "OtherAircraftNeutralGeometry"):
                member = f"Revised/{a}/{name}.csv"
                if member in archive.namelist():
                    aggregate.append((a, name, *comparison(archive, member, out / f"{a}-Lateral/{name}.csv")))
        root = "Revised/SpoilerModes/"
        for actual in sorted((out / "Spoiler-Aerodynamics").glob("*.csv")):
            member = root + actual.name
            if member in archive.namelist() and actual.name not in EXCLUDE:
                aggregate.append(("Airbus", actual.stem, *comparison(archive, member, actual)))
    write(out / "RegressionResults.csv", ("aircraft", "test", "comparison", "changed_fields", "max_numeric_delta"), aggregate)
    return aggregate


def determinism(out, repeat):
    pairs = [(out / "Run", out / "Repeat")]
    pairs += [(out / folder, repeat / folder) for folder in
              ("A320-Longitudinal", "A380-Longitudinal", "A320-Lateral", "A380-Lateral", "Spoiler-Aerodynamics")]
    comparisons = []
    for first, second in pairs:
        a = {p.relative_to(first): p for p in first.rglob("*.csv") if p.name not in EXCLUDE}
        b = {p.relative_to(second): p for p in second.rglob("*.csv") if p.name not in EXCLUDE}
        for key in sorted(a.keys() | b.keys()):
            if key not in a or key not in b:
                status, changes, delta = "Missing on one run", "", ""
            elif filecmp.cmp(a[key], b[key], shallow=False):
                status, changes, delta = "Byte identical", 0, 0
            else:
                status, changes, delta = exact_comparison(read(a[key]), read(b[key]))
                if status == "Identical shared values":
                    status = "Equivalent shared values"
            comparisons.append((first.name, key.as_posix(), status, changes, delta))
    write(out / "DeterminismComparison.csv",
          ("suite", "file", "comparison", "changed_fields", "max_numeric_delta"), comparisons)
    return Counter(row[2] for row in comparisons)


def split_results(out):
    dynamics = read(out / "Run/SchedulingDynamics.csv")
    keys = list(dynamics[0])
    for name, modes in (("RollAuthorityComparison", {"AileronOnly", "RollAssist"}),
                        ("TouchdownAndGoAround", {"Touchdown", "Bounce", "GoAround", "RTO", "Disarmed"}),
                        ("SpeedbrakeAndCombined", {"Speedbrake", "Combined"})):
        write(out / f"{name}.csv", keys, [[r[k] for k in keys] for r in dynamics if r["mode"] in modes])
    transitions=[]
    for aircraft in AIRCRAFT:
        for mode in ("Touchdown","Bounce","GoAround","RTO","Disarmed"):
            trace=read(out / f"Run/Telemetry/{aircraft}_{mode}_0.csv")
            previous=None
            for row in trace:
                state=tuple(row[k] for k in ("main_left","main_right","ground_eligible","ground_status","throttle_pct"))
                if state!=previous:
                    targets=[float(v) for k,v in row.items() if k.startswith("target_")]
                    angles=[float(v) for k,v in row.items() if k.startswith("actual_")]
                    transitions.append((aircraft,mode,row["time_s"],*state,max(targets),max(angles),row["wheel_normal_N"]))
                previous=state
    write(out / "GroundTransitions.csv",("aircraft","mode","time_s","main_left","main_right","dump_target_active",
          "ground_status","throttle_pct","largest_target_deg","largest_actual_deg","wheel_normal_N"),transitions)
    return dynamics


def parameters(out):
    source = Path("AirbusSpoilerController.h").read_text(encoding="utf-8")
    data = []
    for aircraft, brake, roll, rest in re.findall(
            r"inline constexpr Schedule (a\d+)Schedule\{\{([^}]+)\},\{([^}]+)\},([^}]+)\};", source):
        data.append((aircraft.upper(), brake, roll, *rest.split(",")))
    assert len(data) == 2
    write(out / "SchedulingParameters.csv",
          ("aircraft", "speedbrake_group_fractions", "roll_group_fractions", "groups_per_wing",
           "low_ias_kt", "full_ias_kt", "mach_limit_start", "mach_limit_end", "conf3_factor", "full_factor",
           "speedbrake_thrust_limit", "rto_threshold_kt"), data)


def documentation(out, regression, repeat, dynamics):
    total = Counter(r["status"] for r in dynamics)
    interlocks = Counter(r["status"] for r in read(out / "Run/InterlockTests.csv"))
    notes = [
        "# Airbus spoiler scheduling",
        "",
        "The shared allocator takes normalized roll demand, a manual speedbrake request, ground arming, and sensed flight "
        "conditions. It issues per-group targets in the configured actuator range. The existing hydraulic system moves "
        "the surfaces at the calibrated rates, then the unchanged spoiler aerodynamics consume actual deflection.",
        "",
        "F11 → Spoilers has separate roll-assistance and automatic-ground switches, an arm switch, speedbrake slider, "
        "weight-on-wheels status and target/actual angle readouts. Shift+G toggles arming. Ctrl+F3 toggles the scheduled speedbrake "
        "request. F3 and F4 retain the direct per-side diagnostic commands, Shift+F3 retains the symmetric half-travel "
        "diagnostic, and Shift+F4 retains an idle/both-sides "
        "ground dump diagnostic. Both automatic features are enabled initially. Ground spoilers start disarmed.",
        "",
        "## Allocation and interlocks",
        "",
        "Roll assistance is quadratic above 10% normalized demand. The direct aileron commands, rates, mouse profile "
        "and physical joystick scale are retained. The allocator keeps differential priority by reducing the opposite "
        "side's speedbrake allocation if the stronger side reaches its upper bound. Ground dump takes priority over "
        "these scheduled airborne demands. The diagnostic wing toggles can explicitly command the full travel.",
        "",
        "The two A320 and four A380 groups per wing represent aggregated surfaces. SchedulingParameters.csv documents "
        "group fraction limits, IAS-proxy and Mach fade bands, flap factors, thrust limits and high-speed reject thresholds. "
        "These values are provisional simulator assumptions. A320 FULL inhibits speedbrakes and CONF 3 reduces them. "
        "The A380 approach restrictions are graduated, with reduced travel in CONF 3 and FULL. The highest lever demand "
        "sets the thrust interlock. These are normalized lever percentages and do not emulate exact Airbus detents.",
        "",
        "Automatic dump needs arming, near-idle thrust and both main gear sides in resolved contact. A320 uses its two "
        "main legs. A380 uses both wing gear legs. Airborne qualification takes 0.6 s. The idle gate is 3% lever, "
        "and the simulator reject gate uses a prior 70% lever command and a horizontal ground-speed proxy. "
        "Loss of contact cancels full dump immediately "
        "and preserves eligibility for a 0.6 s bounce window. Actual surfaces retract at their normal rate. Thrust "
        "advance cancels the dump and the bounce. Landing qualification clears below 35 kt on both main gear sides "
        "and when touchdown occurs with arming or automation off. The model omits one-leg partial lift dump, reverse-thrust logic, "
        "hydraulic failure logic, auto-brake coupling and any flight-envelope protections.",
        "",
        "## Automated results",
        "",
        f"Interlocks passed {interlocks.get('PASS',0)} cases. Dynamics statuses were {dict(total)}. "
        f"Archived regression table comparisons were {dict(Counter(r[2] for r in regression))}. "
        f"Repeated numerical output comparison was {dict(repeat)}. Timing samples are excluded.",
        "",
        "| Aircraft | Positive roll command | Aileron only (°/s peak) | Assisted (°/s peak) |",
        "|---|---:|---:|---:|",
    ]
    for a in AIRCRAFT:
        for demand in (.25, .5, 1.):
            rows = {r["mode"]: r for r in dynamics if r["aircraft"] == a and r["roll_command"] and float(r["roll_command"]) == demand}
            rates = [float(rows[mode]["peak_roll_deg_s"]) for mode in ("AileronOnly", "RollAssist")]
            notes.append(f"| {a} | {demand:.0%} | {rates[0]:.2f} | {rates[1]:.2f} |")
    notes += [
        "",
        "GroundTransitions.csv lists contact changes, power transitions and deployment changes. Peak wheel loads include "
        "the initial transient of the existing isolated contact model. They should be read with the sampled load histories "
        "and the matched disarmed case.",
        "",
        "Dynamics use the production integrator at 60 Hz with telemetry at 20 Hz. The short bounce is a scripted "
        "vertical displacement followed by resolved wheel contact. The go-around probe measures spoiler retraction "
        "following a thrust advance. These are engineering control-system probes. A full takeoff or approach procedure "
        "is outside their scope.",
        "",
        "Aileron-only, matched airborne requests and ground events retain all raw lift, drag, moments, yaw and wheel "
        "load traces. The 90-case and 96-case approach matrices use the exact accepted archive conditions. SR22 "
        "flight references and shared Harrier geometry probes were checked on the unchanged paths. The native BIN "
        "round-trip passed in CTest. A320 replay continues to read recorded spoiler angles. A380 v6 has no spoiler "
        "channels. F11 controls were build-checked and their commands were exercised through headless tests.",
        "",
    ]
    (out / "EngineeringReport.md").write_text("\n".join(notes), encoding="utf-8")
    (out / "ReferenceSources.md").write_text(
        "# Reference sources\n\n"
        "- [Airbus Safety First, A320 ground spoiler logic](https://safetyfirst.airbus.com/app/themes/mh_newsdesk/documents/archives/a320-family-evolution-of-ground-spoiler-logic.pdf). "
        "Describes the evolution of staged lift dump, thrust lever gating and bounce logic. The simulator uses a conservative two-side gate.\n"
        "- [AAIU Report 2026-004, A320 spoiler functions](https://aaiu.ie/wp-content/uploads/2026/05/Report-2026-004.pdf). "
        "Identifies the real-aircraft roll and speedbrake panels. The simulator groups overlap several positions.\n"
        "- [Airbus A380 Flight Controls Architecture](https://www.fzt.haw-hamburg.de/pers/Scholz/dglr/hh/text_2007_09_27_A380_Flight_Controls.pdf). "
        "Establishes distinct roll, speedbrake and lift-dump roles.\n"
        "- [Airbus A380 Familiarization Course, public copy](https://studylib.net/doc/25803327/532278066-a380-general-familiarization-course--1-). "
        "Describes eight full-aircraft panel pairs and outboard roll participation. Neither A380 source provides "
        "a calibrated allocation for the four simulated groups.\n",
        encoding="utf-8")
    (out / "DataDictionary.md").write_text(
        "# Data dictionary\n\nAngles are in degrees, forces in N, moments in N·m, and speeds in knots unless marked otherwise. "
        "Positive roll and yaw are conventional, with -body Z and -body Y respectively, and pitch is +body X. "
        "Main left/right report the same contact flags used by the controller. Target and actual channels run in group "
        "order from left inboard to left outboard, then right inboard to right outboard. Status numbers correspond to "
        "GroundStatus and SpeedbrakeStatus in AirbusSpoilerController.h. The full archive includes primary regression "
        "telemetry. The repeat regression tree stays alongside the archive.\n",
        encoding="utf-8")


    (out / "BatchInfo.txt").write_text(
        "Build configuration: RelWithDebInfo\n"
        "Baseline commit: 22eec8197226b77974cd98615033a53bc0739942\n"
        f"Accepted calibration archive: {BASELINE}\n"
        "Commands: --airbus-spoiler-scheduling (Run and Repeat), --a320-gear-calibration, "
        "--a380-gear-calibration, --a320-lateral-calibration, --a380-lateral-calibration, "
        "--airbus-spoiler-calibration. Pass a new output directory as the next argument to each command.\n"
        "The existing calibration adapters keep scheduling disabled for a direct comparison to the accepted "
        "aerodynamics. The production scheduling traces explicitly enable it and include an aileron-only control run. "
        "The long retracted comparison runs predate the final parking interlock refinement. The final executable "
        "repeated the scheduling traces, retracted fixed-state samples, deployed spoiler tests and replay checks.\n",
        encoding="utf-8")


def package(out):
    files = {p.relative_to(out).as_posix(): p for p in out.rglob("*") if p.is_file() and p.name != "ArchiveManifest.json"}
    manifest = {n: p.stat().st_size for n, p in sorted(files.items())}
    manifest_file = out / "ArchiveManifest.json"
    manifest_file.write_text(json.dumps(manifest, indent=2)+"\n", encoding="utf-8")
    full = out.with_name(out.name + ".zip")
    seven = Path("C:/Program Files/7-Zip/7z.exe")
    if seven.exists():
        listing = out.with_name(out.name + ".archive-list.txt")
        listing.write_text("\n".join([*manifest, manifest_file.name])+"\n", encoding="utf-8")
        with out.with_name(out.name + ".compression.log").open("w") as log:
            subprocess.run([str(seven), "a", "-tzip", "-mx=3", "-mmt=on", str(full), "@"+str(listing)],
                           cwd=out, stdout=log, stderr=subprocess.STDOUT, check=True)
    else:
        with ZipFile(full, "x", ZIP_DEFLATED, compresslevel=3) as archive:
            for name, path in files.items():
                archive.write(path, name)
            archive.write(manifest_file, manifest_file.name)
    verified_archive(full, manifest)
    review = out.with_name(out.name + "_Review.zip")
    subset = {}
    omitted = []
    with ZipFile(review, "x", ZIP_DEFLATED, compresslevel=4) as archive:
        for name, size in manifest.items():
            representative = name.startswith("Run/Telemetry/")
            large_table = size>30_000_000
            deep_trace = "/Telemetry/" in name or Path(name).name.startswith(("A320_", "A380_", "SR22_"))
            if (deep_trace and not representative) or large_table:
                omitted.append((name,size))
            else:
                archive.write(files[name],name)
                subset[name] = size
        stream=io.StringIO()
        writer=csv.writer(stream)
        writer.writerow(("entry","bytes"))
        writer.writerows(omitted)
        content=stream.getvalue().encode()
        archive.writestr("ReviewOmissions.csv",content)
        subset["ReviewOmissions.csv"]=len(content)
        archive.writestr("ArchiveManifest.json",json.dumps(subset,indent=2)+"\n")
    verified_archive(review, subset)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("repeat_regressions", type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    regression = regressions(out)
    repeat = determinism(out, args.repeat_regressions.resolve())
    dynamics = split_results(out)
    parameters(out)
    documentation(out, regression, repeat, dynamics)
    package(out)


if __name__ == "__main__":
    main()
