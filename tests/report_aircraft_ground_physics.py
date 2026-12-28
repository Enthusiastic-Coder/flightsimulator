"""Collate the Airbus/SR22 ground batch and verify both evidence packages."""

import argparse
from collections import Counter, defaultdict
import csv
import filecmp
import json
import math
from pathlib import Path
import statistics
from zipfile import ZIP_DEFLATED, ZipFile


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def write(path, columns, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def numbers_equal(left, right):
    if left == right:
        return 0.0
    try:
        return abs(float(left) - float(right))
    except (ValueError, TypeError):
        return None


def compare(left, right):
    if not left.is_file() or not right.is_file():
        return "Missing", None, None
    if filecmp.cmp(left, right, shallow=False):
        return "Byte identical", 0, 0.0
    a, b = read(left), read(right)
    if len(a) != len(b) or (a and b and a[0].keys() != b[0].keys()):
        return "Different schema or row count", None, None
    if a and sorted(tuple(row.values()) for row in a) == sorted(tuple(row.values()) for row in b):
        return "Equivalent reordered", 0, 0.0
    changed, maximum, text_changed = 0, 0.0, False
    for x, y in zip(a, b):
        for key, value in x.items():
            if value != y[key]:
                changed += 1
                difference = numbers_equal(value, y[key])
                if difference is not None and math.isfinite(difference):
                    maximum = max(maximum, difference)
                else:
                    text_changed = True
    return ("Numerical roundoff" if changed and not text_changed and maximum <= 1e-8 else "Different",
            changed, maximum)


def diff_files(reference, candidate):
    paths = {
        p.relative_to(folder)
        for folder in (reference, candidate)
        for p in folder.rglob("*.csv")
        if p.name not in {"GroundStepTiming.csv", "SolverCost.csv", "PerformanceComparison.csv",
                          "SpoilerEvaluationCost.csv", "StaticWheelLoadComparison.csv"}
    }
    rows = []
    for path in sorted(paths):
        disposition, changes, maximum = compare(reference / path, candidate / path)
        rows.append(dict(file=path.as_posix(), verdict=disposition, changed_fields=changes,
                         max_absolute_difference=maximum))
    return rows


def verify(path, expected):
    with ZipFile(path) as bundle:
        members = bundle.infolist()
        unique = {member.filename: member.file_size for member in members}
        if len(members) != len(unique) or set(unique) != set(expected) | {"ArchiveManifest.json"}:
            raise ValueError(f"Unexpected ZIP entries in {path}")
        manifest = json.loads(bundle.read("ArchiveManifest.json"))
        if manifest != expected or any(unique[name] != size for name, size in manifest.items()):
            raise ValueError(f"ZIP manifest mismatch in {path}")
        broken = bundle.testzip()
        if broken:
            raise ValueError(f"CRC failure for {broken} in {path}")
    return dict(path=str(path.resolve()), bytes=path.stat().st_size, entries=len(unique),
                verification="Manifest, size, count, read-back and CRC passed")


def package(out, review, significant):
    paths = {
        p.relative_to(out).as_posix(): p
        for p in sorted(out.rglob("*"))
        if p.is_file() and p.name not in {"ArchiveManifest.json", "ReviewOmissions.csv"}
    }
    if review:
        selected = {}
        omitted = []
        for name, path in paths.items():
            top = "/" not in name
            ground_raw = name.startswith(("VerifiedGround/Revised/", "VerifiedGround/LegacyGround/"))
            representative = ground_raw and any(token in path.name for token in
                ("Parked_", "Wet_", "Touchdown_", "Dump", "Rejected", "GearGeometry", "TestManifest", "GroundStep"))
            include = top or (ground_raw and (representative or path.stem in significant)) or (
                name.startswith(("Measured/","VerifiedGround/")) and path.name.endswith((".log", ".bin")))
            if include:
                selected[name] = path
            else:
                omitted.append(dict(path=name, bytes=path.stat().st_size,
                                    reason="Complete evidence retained in full ZIP"))
        write(out / "ReviewOmissions.csv", ["path", "bytes", "reason"], omitted)
        selected["ReviewOmissions.csv"] = out / "ReviewOmissions.csv"
        paths = selected
    files = {name: path.stat().st_size for name, path in paths.items()}
    target = out.parent / (out.name + ("_Review" if review else "") + ".zip")
    if not review:
        (out / "ArchiveManifest.json").write_text(json.dumps(files, indent=2) + "\n", encoding="utf-8")
    with ZipFile(target, "w", compression=ZIP_DEFLATED, compresslevel=3, allowZip64=True) as archive:
        for name, path in paths.items():
            archive.write(path, name)
        archive.writestr("ArchiveManifest.json", json.dumps(files, indent=2) + "\n")
    return verify(target, files)


FLEET = ("A320", "A380", "SR22")


def collate(out, archived, reuse_airborne=False):
    measured = out / "Measured"
    stages = {s: out / "VerifiedGround" / s for s in ("LegacyGround", "Revised", "Repeat")}
    statuses = {}
    manifests = []
    metrics = []
    loads = []
    tyre_checks = []
    turning = []
    significant = set()
    for stage, folder in stages.items():
        trials = read(folder / "TestManifest.csv")
        statuses[stage] = dict(Counter(row["status"] for row in trials))
        for row in trials:
            manifests.append(dict(stage=stage, **row))
            if row["status"] != "Completed":
                significant.add(row["id"])
            if stage == "Repeat":
                continue
            data = read(folder / (row["id"] + ".csv"))
            stations = list(dict.fromkeys(item["assembly"] for item in data))
            summaries = [item for item in data if stations and item["assembly"] == stations[0]]
            speeds = [float(item["speed_mps"]) for item in summaries]
            times = [float(item["time_s"]) for item in summaries]
            max_decel = max(((a-b)/(v-u) for a,b,u,v in zip(speeds,speeds[1:],times,times[1:])), default=0)
            final = summaries[-1] if summaries else {}
            if stage == "Revised":
                by_wheel = defaultdict(list)
                for item in data:
                    by_wheel[item["assembly"]].append(item)
                for wheel, samples in by_wheel.items():
                    loaded = [item for item in samples if float(item["normal_N"]) > 1]
                    fractions = [math.hypot(float(item["fx_tyre_N"]), float(item["fy_tyre_N"])) /
                                 (float(item["surface_mu"])*float(item["normal_N"]))
                                 for item in loaded if float(item["surface_mu"]) > 0]
                    tyre_checks.append(dict(id=row["id"], assembly=wheel, loaded_samples=len(loaded),
                        min_slip=min((float(item["slip"]) for item in samples), default=0),
                        max_slip=max((float(item["slip"]) for item in samples), default=0),
                        peak_lateral_slip_mps=max((abs(float(item["lateral_speed_mps"])) for item in samples), default=0),
                        peak_abs_longitudinal_N=max((abs(float(item["fx_tyre_N"])) for item in samples), default=0),
                        peak_abs_lateral_N=max((abs(float(item["fy_tyre_N"])) for item in samples), default=0),
                        peak_grip_fraction=max(fractions,default=0),
                        grip_violations=sum(fraction > 1.000000001 for fraction in fractions),
                        airborne_traction_violations=sum(float(item["normal_N"]) == 0 and
                            (float(item["fx_tyre_N"]) != 0 or float(item["fy_tyre_N"]) != 0)
                            for item in samples)))
                if row["scenario"].startswith("Taxi"):
                    radii = [float(item["speed_mps"])/abs(math.radians(float(item["yaw_rate_deg_s"])))
                             for item in summaries if abs(float(item["yaw_rate_deg_s"])) > 0.5
                             and float(item["speed_mps"]) > 2]
                    turning.append(dict(id=row["id"], samples=len(radii),
                        median_turning_radius_m=statistics.median(radii) if radii else None,
                        final_heading_deg=final.get("heading_deg"), final_lateral_m=final.get("lateral_m")))
            static = row["scenario"] == "Parked" or row["scenario"].startswith("Slope")
            reference_weight = float(row["mass_kg"])*9.80665
            tail = [row for row in summaries if float(row["time_s"]) > 10]
            normal = statistics.mean(float(row["total_normal_N"]) for row in tail) if tail else None
            if static:
                for item in data[-len(stations):] if stations else []:
                    loads.append(dict(stage=stage,id=row["id"],aircraft=row["aircraft"],assembly=item["assembly"],
                                      actual_normal_N=item["normal_N"],expected_static_N=item["expected_static_N"],
                                      total_normal_N=item["total_normal_N"],weight_N=reference_weight))
            metrics.append(dict(stage=stage, **row, max_deceleration_mps2=max_decel,
                final_heading_deg=final.get("heading_deg"), final_lateral_m=final.get("lateral_m"),
                late_average_normal_N=normal, weight_N=reference_weight,
                final_normal_N=final.get("total_normal_N"), final_pitch_deg=final.get("pitch_deg"),
                minimum_brake_pressure=min((float(item["brake_pressure"]) for item in data),default=None),
                peak_abs_slip=max((abs(float(item["slip"])) for item in data),default=None),
                peak_brake_torque_Nm=max((float(item["brake_torque_Nm"]) for item in data),default=None),
                first_spoiler_eligible_s=next((item["time_s"] for item in summaries if item["spoiler_eligible"]=="1"),None)))
    coverage = [
        {"id":"AIRPORT_STANDS","status":"Not run","reason":"Isolated terrain fixtures do not load the Heathrow or Gibraltar scenery."},
        {"id":"A380_REAR_AXLE_STEERING","status":"Not represented","reason":"The current body-gear force station aggregates fixed and steerable axles."},
        {"id":"LIVE_RENDER_LOD_REPLAY_MP4","status":"Not run","reason":"Headless calibration did not inspect graphical output."},
        {"id":"AUDI_AND_HARRIER_DRIVING","status":"Not run","reason":"Original path checked statically. No dedicated driving fixture in this batch."},
        {"id":"TRANSITION_UNDULATION","status":"Not run","reason":"Isolated terrain fixtures use flat and sloping planes."},
        {"id":"SUSPENSION_ENERGY_BALANCE","status":"Not run","reason":"No separate energy-balance integration at solver substep resolution."},
    ]
    write(out/"CoverageExceptions.csv",["id","status","reason"],coverage)
    write(out/"TestManifest.csv", [*manifests[0],"reason"], [*manifests,*coverage])
    write(out/"StaticWheelLoadComparison.csv", list(loads[0]), loads)
    write(out/"AllGroundResults.csv", list(metrics[0]), metrics)
    for name, fields in {
        "LongitudinalSlipTests":"id assembly loaded_samples min_slip max_slip peak_abs_longitudinal_N",
        "LateralSlipTests":"id assembly loaded_samples peak_lateral_slip_mps peak_abs_lateral_N",
        "CombinedFrictionTests":"id assembly loaded_samples peak_grip_fraction grip_violations airborne_traction_violations",
    }.items():
        write(out/(name+".csv"),fields.split(),tyre_checks)
    write(out/"TurningRadiusComparison.csv",list(turning[0]),turning)
    write(out/"OtherVehicleRegression.csv",["vehicle","status","evidence"],[
        dict(vehicle=name,status="Static isolation only", evidence="Original wheel contact and control path retained")
        for name in ("Harrier","Audi")])
    write(out/"ReplayCompatibility.csv",["vehicle","test","status"],[
        dict(vehicle=row["aircraft"],test=row["id"],status=row["replay"]) for row in manifests
        if row["stage"]=="Revised" and row["replay"]] +
        [dict(vehicle="Shared BIN",test="NativeRecordingRoundTrip",status=
            "Passed" if "100% tests passed" in (out/"CTest-Final.log").read_text(encoding="utf-8-sig") else "See CTest log")])
    for name, criteria in {
        "StaticGroundEquilibrium": lambda s:s=="Parked" or s.startswith("Slope"),
        "GroundResetValidation":lambda s:s=="Parked" or s.startswith("Slope"),
        "SuspensionSettlingComparison":lambda s:s in {"Drop","Parked"} or s.startswith("Slope"),
        "SuspensionDropTestSummary":lambda s:s in {"Drop","Touchdown"},
        "ContactTimestepSensitivity":lambda s:s in {"Drop","Touchdown"},
        "WheelSpinUpComparison":lambda s:s=="Touchdown",
        "RollingResistanceComparison":lambda s:s=="Coast",
        "ParkingBrakeTests":lambda s:s in {"Parked","Taxi_release_restart"},
        "DifferentialBrakingTests":lambda s:"differential" in s,
        "TaxiTestSummary":lambda s:s.startswith("Taxi"),
        "TakeoffGroundRollComparison":lambda s:s=="Takeoff",
        "LandingRolloutComparison":lambda s:s.startswith(("Rollout","Wet","Dump","Landing","Coast","Split")),
        "StoppingDistanceComparison":lambda s:s.startswith(("Rollout","Wet","Dump","Landing","Split","Rejected")),
        "SurfaceFrictionComparison":lambda s:s.startswith(("Wet","Split","Rollout")),
        "AntiSkidComparison":lambda s:s.startswith("Wet"),
        "GroundSpoilerInteraction":lambda s:s.startswith(("Dump","Landing","Rejected","Rollout","Touchdown_go_around")),
        "GroundContactTransitionTests":lambda s:s in {"Takeoff","Drop","Touchdown","Landing_auto_dump","Rejected_takeoff","Touchdown_go_around"},
        "RejectedTakeoffTests":lambda s:s=="Rejected_takeoff",
    }.items():
        write(out/(name+".csv"),list(metrics[0]),[row for row in metrics if criteria(row["scenario"])])
    geometry = {}
    for stage,label in (("LegacyGround","Original"),("Revised","Revised")):
        geometry[label] = read(stages[stage]/"GearGeometryAudit.csv")
        write(out/(label+"GroundParameters.csv"),list(geometry[label][0]),geometry[label])
    write(out/"GearGeometryAudit.csv",list(geometry["Revised"][0]),geometry["Revised"])
    write(out/"SteeringParameters.csv",["aircraft","assembly","model","limit_deg","rate_deg_s","inputs"],[
        dict(aircraft=aircraft,assembly="nose",model="commanded with speed taper",limit_deg="75 to 6",
             rate_deg_s=65,inputs="7/8, mouse rudder/steer, joystick yaw") for aircraft in ("A320","A380")
    ]+[dict(aircraft="SR22",assembly="nose",model="velocity-aligning free caster",limit_deg=30,
            rate_deg_s=85,inputs="Differential main brakes B+7/8 and aerodynamic rudder")])
    for filename, columns in {
        "SuspensionParameters":"aircraft assembly stroke_m stiffness_N_m",
        "WheelInertiaParameters":"aircraft assembly radius_m inertia_kg_m2",
        "TyreFrictionParameters":"aircraft assembly peak_mu rolling_resistance",
        "BrakeParameters":"aircraft assembly brake_force_design_load_ratio",
    }.items():
        write(out/(filename+".csv"),columns.split(),geometry["Revised"])
    timings = [dict(stage=stage,**item) for stage,folder in stages.items()
               for item in read(folder/"GroundStepTiming.csv")]
    write(out/"PerformanceComparison.csv",list(timings[0]),timings)
    comparison = diff_files(stages["Revised"],stages["Repeat"])
    diff_fields = ["file","verdict","changed_fields","max_absolute_difference"]
    write(out/"DeterminismComparison.csv",diff_fields,comparison)
    regressions=[]
    if reuse_airborne:
        # The correction from FinalGround to VerifiedGround changes only the
        # ground test fixtures. Reuse comparisons of the completed airborne runs.
        cached = {(row["suite"],row["file"]): row for aircraft in FLEET
                  for row in read(out/(aircraft+"Regression.csv"))}
        for row in cached.values():
            row["max_absolute_difference"] = float(row["max_absolute_difference"]) \
                if row["max_absolute_difference"] else None
            regressions.append(row)
    else:
        for name in ("MultiAircraft","A320-Lateral","A380-Lateral","SR22","Scheduling"):
            new = measured / ("Post"+name)
            for entry in diff_files(archived/name,new):
                regressions.append(dict(suite=name,**entry))
    for aircraft in FLEET:
        wanted = {"MultiAircraft", "Scheduling", aircraft+"-Lateral"} if aircraft!="SR22" else {"MultiAircraft","SR22"}
        write(out/(aircraft+"Regression.csv"),["suite",*diff_fields],
              [row for row in regressions if row["suite"] in wanted])
    return statuses, metrics, comparison, regressions, significant


def report(out, statuses, metrics, comparison, regressions):
    counts = Counter(row["verdict"] for row in comparison)
    reg = Counter(row["verdict"] for row in regressions)
    by_suite = {}
    for row in regressions:
        by_suite.setdefault(row["suite"],Counter())[row["verdict"]]+=1
    regression_lines = chr(10).join(f"- {suite} {dict(summary)}" for suite,summary in by_suite.items())
    revised = [row for row in metrics if row["stage"] == "Revised"]
    parked = []
    for row in revised:
        normal = row["late_average_normal_N"]
        if row["scenario"] == "Parked" and normal is not None:
            error = 100*(normal/row["weight_N"]-1)
            parked.append(f'| {row["aircraft"]} | {float(row["mass_kg"]):,.0f} | {normal:,.0f} | {error:+.2f}% |')
    rollout = []
    for row in revised:
        if row["scenario"] in {"Wet", "Wet_anti_skid_off", "Split", "Dump_manual", "Rejected_takeoff"}:
            stopped = float(row["first_stop_s"])
            stop = f"{stopped:.2f}" if stopped >= 0 else "—"
            rollout.append(f'| {row["aircraft"]} | {row["scenario"]} | {float(row["distance_m"]):.1f} | '
                           f'{stop} | {float(row["final_speed_mps"]):.2f} | {row["status"]} |')
    rejected = [row for row in revised if row["scenario"] == "Rejected_takeoff"]
    shock = "; ".join(f'{row["aircraft"]} peak geometric compression {float(row["peak_stroke_m"]):.3f} m'
                      for row in rejected)
    no_rotation = [row["id"] for row in revised if row["status"] == "Liftoff not sustained"]
    takeoff_note = ", ".join(no_rotation) or "Every revised takeoff window sustained airborne flight."
    static_fallback = [row["id"] for row in revised if row["scenario"]=="Parked" and any(
        item["expected_static_N"]=="0" for item in read(out/"VerifiedGround"/"Revised"/(row["id"]+".csv"))[-5:])]
    fallback_note = ", ".join(static_fallback) or "None"
    failures = ", ".join(row["id"] for row in revised if row["status"] != "Completed") or "None"
    ground_cases = ("_Ground_takeoff", "_Rollout", "SR22DynamicSummary.csv")
    regression_peak = max((row["max_absolute_difference"] or 0 for row in regressions
                           if row["suite"]!="Scheduling" and not any(case in row["file"] for case in ground_cases)),
                          default=0)
    metadata = f"Ground case dispositions {statuses}. Deterministic repeat {dict(counts)}. Archived aircraft comparisons {dict(reg)}."
    (out/"ExecutiveSummary.md").write_text(f"""# Aircraft ground physics calibration

{metadata}

The tests cover a provisional aircraft contact, suspension, tyre grip and braking model.
See EngineeringReport.md for the methodology, observed loads and limitations.
""", encoding="utf-8")
    grip = read(out/"CombinedFrictionTests.csv")
    grip_violations = sum(int(row["grip_violations"]) for row in grip)
    airborne_traction = sum(int(row["airborne_traction_violations"]) for row in grip)
    (out/"EngineeringReport.md").write_text(f"""# A320, A380 and SR22 ground physics calibration

{metadata}

## Implementation

The legacy suspension could report contact in a clearance envelope with zero load. It
integrated separator motion against a hard stop and separately capped braking and cornering
forces. Some input paths changed wheel rotation directly. The revised three-aircraft path
resolves the unloaded contact point against the terrain plane, measures its local normal,
and removes the existing SDK height clearance bias locally. Relative patch velocity
includes angular motion and subtracts surface velocity. Weight-on-wheels requires normal
load above 1% of the station design load. The A380 combines wing and body gear per side
for the existing ground-spoiler interlocks.

The original gear attachments, gear strokes, design masses and stiffness/damping remain
the starting inputs. Compression uses measured geometry, a unilateral spring, progressive
bump stop, gradual damper engagement and a six-design-load numerical cap. Loads are applied
at the resolved patch relative to the authored CG. Parking fits terrain and uses a heave,
roll and pitch static-load estimate where available.

The wheel solver advances tyre rotation in steps of at most 1/240 s, using slip, wheel
inertia, brake torque, rolling resistance and a shared grip limit. Unloaded wheels produce
zero runway forces. A provisional Airbus anti-skid controller releases and reapplies
pressure according to slip. B uses partial braking, Shift+B uses full braking and the
toolbar uses the same brake mechanism. SR22 uses a rate-limited approximation to a free
caster, with independent B+7/8 differential braking. Its aerodynamic rudder remains
independent. Harrier, Audi and non-wheel contact springs retain the original solver.

The normal reaction is computed as max(0, kx + progressive bump term + c ×
compression rate × contact engagement), with the design-load bound applied afterward.
The longitudinal slip ratio is (radius × wheel angular speed − ground speed) divided
by max(2 m/s, absolute tread speed, absolute ground speed). Longitudinal and lateral
forces share the limit μ × resolved normal load. Tyre reaction torque is opposite
the contact force times radius. Brake torque is bounded by the torque needed to stop
the wheel during one internal step.

## Geometry and source basis

The A320 and SR22 retain three separately located physical stations. The A380 retains five
stations, with aggregate loads and phases for the nose, wing and body assemblies. The
imported 22 A380 tyres retain their pivots. The model has no independent wheel/axle load
distribution or separate rear body-axle steering. Tight turns, rough surfaces and transient
bogie loading remain less resolved than the imported geometry. Existing gear retraction,
bogie rendering, door rendering and replay channels are used.

Provisional peak dry friction inputs are 0.72 (A320), 0.74 (A380) and 0.68 (SR22). Reduced
grip uses a 0.52 multiplier, and split grip applies it on the right. These scenarios do
not model water depth, hydroplaning, tyre and brake temperature or OEM anti-skid software.
Inertias are effective assembly estimates. The production terrain resolver is used by
the aircraft; isolated cases use a plane, with optional pitch and cross slope. Reverse
thrust was not added. Refer to ReferenceSources.md for the documented architecture and
generic tyre test evidence.

## Static wheel loads

The table uses the mean late normal reaction for flat parked runs. Engines are at idle.

| Aircraft | Mass (kg) | Normal reaction (N) | Difference from weight |
|---|---:|---:|---:|
{chr(10).join(parked)}

StaticWheelLoadComparison.csv contains individual expected and resolved reactions.
The preload fit falls back to nominal placement when it cannot find a supported equilibrium.
The A380 fit can use bump-stop compliance. Parked probes that fell back: {fallback_note}. Their measured
initial settling loads should be reviewed before accepting the heavy parking setup.
ContactTimestepSensitivity.csv presents the 60, 120 and 240 Hz tests.

## Selected landing and rejected-takeoff probes

Distance is total path distance in the measurement window. The first stop uses a
0.5 m/s threshold. A dash indicates the run did not reach this threshold.

| Aircraft | Scenario | Window distance (m) | First stop (s) | Final speed (m/s) | Result |
|---|---|---:|---:|---:|---|
{chr(10).join(rollout)}

Non-complete revised outcomes: {failures}.
Takeoff cases without sustained liftoff: {takeoff_note}.
Rejected takeoff compression: {shock}.

Original Airbus rotation fixture used positive elevator and was corrected after checking the
existing dynamic pulse traces. The delivered tests use the nose-up deflection sign for each
aircraft, with no change to any control-surface limit or aerodynamic coefficient.
Compression telemetry measures penetration of the unloaded point projected along the
strut. It can exceed the authored mechanical stroke in a hard event. Animation is
limited to physical travel, and the overtravel remains visible as a diagnostic rather
than clamped out of the CSV. Earlier fixture iterations are retained in the full archive.

The revised telemetry check observed {grip_violations} combined-grip violations and
{airborne_traction} unloaded-wheel traction violations at the recorded sample times.

## Regressions and remaining validation

{regression_lines}

The native CTest exercises the existing serializer. Touchdown and rollout BIN fixtures are
produced with the production integrator. They retain pose, wheel phase, steering and
suspension fields. Contact loads and brake telemetry are live-only. No full LOD, terrain
park placement, shadow/reflection appearance or MP4 review was performed.

The matched legacy solve uses binary brake selection and does not reproduce debug wheel
driving or the original direct wheel-rate edits for partial braking. Older static wheel
loads are excluded from the airborne result comparison because ground forces are the
intentional change. Airborne archive comparisons have a maximum comparable numeric difference of {regression_peak:.8g}
across raw columns. The scheduling comparison also includes intentionally changed runway
contact. SR22 standalone rollout and ground-takeoff telemetry also changed with the
new suspension and tyre model. Missing outputs, guarded cases and numerical differences are identified
in the CSV evidence. The batch does not exercise an independently driven Audi or Harrier.
GroundStepTiming.csv measures complete solver-step CPU wall time and is excluded from
deterministic numerical comparisons. Compare timings cautiously under concurrent load.

Use FlightSimulator.exe --ground-calibration with a new output directory to reproduce
the tests. The --ground-calibration-legacy option uses the same test fixture and the
previous wheel solver. F11 Ground Physics launches the revised run in a separate process.
""", encoding="utf-8")
    (out/"ReferenceSources.md").write_text("""# Public engineering references

- [Airbus A320 airport and maintenance planning](https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2024-06/AC_A320_0624.pdf#page=357).
  Gear footprint and tyre dimensions. The simulation preserves authored effective radii.
- [Airbus A380 airport and maintenance planning](https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2023-12/ac_a380_1223.pdf#page=71).
  Nose, wing and body gear wheel arrangement, body steering and brake allocation.
- [Cirrus SR22 POH, P/N 13772-004](https://daedalusaviation.co.uk/wp-content/uploads/2018/07/POH.pdf#page=439).
  Caster nose gear and differential braking.
- [NASA aircraft tyre cyclic braking and anti-skid tests](https://ntrs.nasa.gov/citations/19720016364).
  Dependence on slip, load and surface. Supports the curve structure only.
- [NASA pressure-modulated anti-skid testing](https://ntrs.nasa.gov/citations/19770013135).
  Release/reapplication behaviour and dry versus reduced grip. This is not an Airbus control specification.
""", encoding="utf-8")
    (out/"DataDictionary.md").write_text("""# Data dictionary

- Raw forces are in N, moments in N m, ground speed in m/s, distance in m and time in s.
  Body axes are +X right, +Y up and −Z forward.
- Wheel longitudinal force is positive forward along the steered tangent. Lateral force
  is positive to the right. Slip is positive for tread overspeed. Normal load is positive up.
- Raw wheel RPM is positive for forward rolling. The existing replay sign and units are
  preserved. Expected static reaction is an elastic support estimate. Zero in that
  column indicates the support solver did not produce a feasible fit.
- Summary values of −1 mean the event was absent. A blank means unavailable.
- First-stop time is the first sample below 0.5 m/s. Distance is the full measured path.
- Brake request and pressure are fractions. Pressure is the modulation fraction, not Pa.
- GroundStepTiming reports complete-step CPU time in microseconds.
- ReviewOmissions.csv lists entries retained only in the full ZIP.
""", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("archived",type=Path)
    parser.add_argument("--reuse-airborne",action="store_true")
    args=parser.parse_args()
    out=args.output.resolve()
    statuses,metrics,comparison,regression,significant = collate(out,args.archived,args.reuse_airborne)
    report(out,statuses,metrics,comparison,regression)
    print("Engineering report generated; packaging review evidence.",flush=True)
    review=package(out,True,significant)
    print(f'Review CRC verified for {review["entries"]} entries; packaging full evidence.',flush=True)
    full=package(out,False,significant)
    print(json.dumps({"full":full,"review":review},indent=2))


if __name__=="__main__":
    main()
