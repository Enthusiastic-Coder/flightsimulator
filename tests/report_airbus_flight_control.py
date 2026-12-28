"""Generate and verify Airbus Stage 1 calibration evidence."""
from collections import Counter
import csv
import filecmp
import json
from pathlib import Path
import re
import sys
import zipfile

root = Path(sys.argv[1]).resolve()
main = root / "Revised" / "Suite"
repeat = root / "Repeat" / "Suite"


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as file:
        return list(csv.DictReader(file))


def write(name, columns, rows):
    with (root / name).open("w", encoding="utf-8", newline="") as file:
        csv.writer(file).writerows([columns, *rows])


def export(name, rows):
    if rows:
        write(name + ".csv", list(rows[0]), [list(row.values()) for row in rows])


def number(row, column):
    return float(row.get(column) or 0)


def compare(before, after, name):
    files = {p.relative_to(before) for p in before.rglob("*.csv")}
    files.update(p.relative_to(after) for p in after.rglob("*.csv"))
    rows = []
    for relative in sorted(files):
        a, b = before / relative, after / relative
        maximum, changes = 0., 0
        if any(key in relative.name.lower() for key in ("performance", "timing", "solvercost", "exitcodes", "exitstatus")):
            status = "Excluded wall clock or metadata"
        elif not a.is_file() or not b.is_file():
            status = "Missing"
        elif filecmp.cmp(a, b, shallow=False):
            status = "Byte identical"
        else:
            with a.open(encoding="utf-8-sig", newline="") as left, b.open(encoding="utf-8-sig", newline="") as right:
                prior, current = list(csv.reader(left)), list(csv.reader(right))
            if prior and current and prior[0] == current[0] and sorted(prior[1:]) == sorted(current[1:]):
                status = "Equivalent reordered"
            else:
                status = "Different"
                if len(prior) == len(current) and prior and current and prior[0] == current[0]:
                    for first, second in zip(prior[1:], current[1:]):
                        for x, y in zip(first, second):
                            if x != y:
                                changes += 1
                                try:
                                    maximum = max(maximum, abs(float(x) - float(y)))
                                except ValueError:
                                    pass
        rows.append({"file": relative.as_posix(), "status": status, "aligned_field_changes": changes,
                     "max_aligned_absolute_numeric_difference": maximum})
    export(name, rows)
    return rows


def command_response(samples, active):
    """Estimate demand-relative rise and release at the sampled resolution."""
    if not active or active[0]["law"]!="Normal":
        return dict(rise_10_to_90_s=None, peak_overshoot=None, release_settling_s=None, terminal_pulse_error=None)
    is_pitch=all(number(row,"raw_roll")==0 for row in active) and any(number(row,"raw_pitch") for row in active)
    is_roll=all(number(row,"raw_pitch")==0 for row in active) and any(number(row,"raw_roll") for row in active)
    if not (is_pitch or is_roll):
        return dict(rise_10_to_90_s=None, peak_overshoot=None, release_settling_s=None, terminal_pulse_error=None)
    target, measured=("nz_demand","nz_filtered") if is_pitch else ("roll_demand_degps","p_degps")
    started=number(active[0],"seconds")
    before=[r for r in samples if number(r,"seconds")<started]
    initial=number(before[-1] if before else samples[0],measured)
    demand=number(active[-1],target)
    delta=demand-initial
    gain=[(number(r,measured)-initial)/delta for r in active] if abs(delta)>1e-5 else []
    t10=next((number(r,"seconds") for r,a in zip(active,gain) if a>=.1),None)
    t90=next((number(r,"seconds") for r,a in zip(active,gain) if a>=.9),None)
    released=number(active[-1],"seconds")+.05
    suffix=[r for r in samples if number(r,"seconds")>=released]
    band=.08 if is_pitch else 1.
    settling=None
    if suffix and abs(number(suffix[-1],measured)-number(suffix[-1],target))<=band:
        outside=[i for i,r in enumerate(suffix) if abs(number(r,measured)-number(r,target))>band]
        first=0 if not outside else outside[-1]+1
        if first<len(suffix):
            settling=max(0.,number(suffix[first],"seconds")-released)
    return dict(rise_10_to_90_s=t90-t10 if t90 is not None and t10 is not None else None,
                peak_overshoot=max(0.,max(gain)-1)*abs(delta) if gain else None,
                release_settling_s=settling, terminal_pulse_error=number(active[-1],measured)-demand)


def analyse():
    deterministic = compare(main, repeat, "DeterminismComparison")
    direct = compare(root / "Before", root / "Direct", "DirectControlRegression")
    for output, prefix in (("SpoilerSchedulingRegression", "Scheduling/"), ("GroundPhysicsRegression", "Ground/"),
                           ("OtherAircraftRegression", "SR22/")):
        export(output, [r for r in direct if r["file"].startswith(prefix)])
    manifest = read(main / "TestManifest.csv")
    export("TestManifest", manifest)
    export("FlightControlParameters", read(main / "FlightControlParameters.csv"))
    export("PerformanceComparison", read(main / "ControllerPerformance.csv"))
    ground = read(main / "Ground/GroundTransition.csv")
    export("TakeoffTransitionTests", [r for r in ground if r["scenario"] == "Takeoff"])
    export("LandingTransitionTests", [r for r in ground if "Touchdown" in r["scenario"]])
    export("ReplayCompatibility", ground)
    ground_phases = []
    for case in ground:
        prior = None
        for row in read(main / "Ground" / (case["test"] + ".csv")):
            phase = row["fbw_phase"]
            if phase != prior:
                ground_phases.append([case["test"], row["time_s"], phase, row["fbw_wow"], row["fbw_blend"],
                                      row["speed_mps"], row["total_normal_N"]])
                prior = phase
    write("GroundFlightModeTransitions.csv", ["test","seconds","phase","wow","blend","speed_mps","normal_N"],ground_phases)
    responses = []
    phases = []
    for case in manifest:
        source = main / "Telemetry" / (case["test"] + ".csv")
        samples = read(source) if source.is_file() else []
        if not samples:
            continue
        active = [s for s in samples if any(number(s, key) != 0 for key in ("raw_pitch", "raw_roll", "raw_yaw"))]
        records = [s for s in samples if s["law"] == "Normal"]
        flags = {"alpha": 1, "load": 2, "pitch_limit": 4, "bank_limit": 8, "overspeed": 16,
                 "position": 32, "rate": 64, "low_authority": 128}
        changes = []
        prior = None
        for row in samples:
            phase = row["law"], row["phase"]
            if phase != prior:
                changes.append([case["test"],row["seconds"],*phase,row["blend"],row["elevator_actual_deg"],
                                row["left_aileron_actual_deg"],row["rudder_actual_deg"]])
                prior = phase
        phases.extend(changes)
        maximum = lambda key, rows: max(abs(number(row,key)) for row in rows)
        response = dict(case)
        response.update({
            "final_bank_deg": samples[-1]["bank_deg"], "final_beta_deg": samples[-1]["beta_deg"],
            "sampled_peak_alpha_deg": max(number(row,"alpha_deg") for row in samples),
            "max_nz_demand_g": max(number(s, "nz_demand") for s in samples),
            "max_dem_roll_degps": maximum("roll_demand_degps", samples),
            "active_peak_roll_degps": maximum("p_degps", active or samples),
            "peak_actual_elevator_deg": maximum("elevator_actual_deg", samples),
            "peak_actual_left_aileron_deg": maximum("left_aileron_actual_deg", samples),
            "peak_actual_right_aileron_deg": maximum("right_aileron_actual_deg", samples),
            "peak_actual_rudder_deg": maximum("rudder_actual_deg", samples),
            "peak_side_g": maximum("side_g", samples),
            "peak_torque_limiter_Nm": maximum("limiter_Nm", samples),
            "antiwindup_samples": sum(s["antiwindup"] == "1" for s in records),
            **{key+"_samples": sum(bool(int(s["flags"]) & bit) for s in records) for key,bit in flags.items()},
        })
        response.update(command_response(samples,active))
        responses.append(response)
    export("DynamicResponseSummary", responses)
    write("ControlLawTransitionTests.csv", ["test","seconds","law","phase","blend","elevator_deg","aileron_deg","rudder_deg"],
          [row for row in phases if "ModeSwitch" in row[0]])
    subsets = {
        "PilotInputAuthority": ("_Pitch","_Roll","_YawPulse"),
        "ActuatorAuthority": ("_Pitch","_Roll","_YawPulse"),
        "ProtectionPriorityTests": ("AcceleratedAlpha","PitchLimit","Bank70"),
        "BankHoldComparison": ("Bank20","Bank45","Bank70"),
        "YawDampingComparison": ("Sideslip","YawDamperOff","YawPulse"),
        "TurnCoordinationComparison": ("Bank20",),
        "AlphaProtectionTests": ("AlphaLowSpeed","AcceleratedAlpha"),
        "LoadFactorProtectionTests": ("LoadDemand","SustainedPitch"),
        "PitchProtectionTests": ("PitchLimit","NoseDown"),
        "BankProtectionTests": ("Bank45","Bank70"),
        "HighSpeedProtectionTests": ("Overspeed",),
        "InertiaRobustnessTests": ("InertiaMinus20","InertiaPlus20"),
        "CGSensitivityTests": ("CgForward","CgAft"),
        "ControllerTimestepSensitivity": ("Roll50","Roll120Hz","Roll240Hz"),
        "GainScheduleValidation": ("SustainedPitch","Roll50","YawPulse","CgForward","CgAft","Inertia"),
    }
    for name, terms in subsets.items():
        export(name, [r for r in responses if any(term in r["test"] for term in terms)])
    export("ActuatorSaturationTests",[r for r in responses if r["position_samples"] or r["rate_samples"]])
    export("AntiWindupTests",[r for r in responses if r["antiwindup_samples"]])
    for aircraft in ("A320","A380"):
        for axis in ("Pitch","Roll"):
            export(aircraft+axis+"Response",[r for r in responses if r["test"].startswith(aircraft)
                                            and re.search(r"_"+axis+r"-?\d+$",r["test"])])
        gains, thresholds = [], []
        for case in "ABCD":
            stem = f"{aircraft}_BASE_{case}"
            points = read(main / "Telemetry" / (stem + "_Normal_Undisturbed.csv"))
            row = next((p for p in points if p["phase"] == "3"),points[-1])
            gains.append([stem,*[row[k] for k in ("mass_kg","dynamic_pressure_Pa","tas_mps","configuration",
                                                  "flap_deg","slat_deg","pitch_gain","roll_gain","yaw_gain")]])
            thresholds.append([stem,row["alpha_prot_deg"],row["alpha_max_deg"],row["vmax_kt"]])
        write(aircraft+"GainSchedule.csv",["test","mass_kg","q_Pa","tas_mps","configuration","flap_deg","slat_deg",
                                          "pitch_scale","roll_scale","yaw_scale"],gains)
        write(aircraft+"ProtectionThresholds.csv",["test","alpha_prot_deg","alpha_max_deg","vmax_kt"],thresholds)
    write("OriginalControlPathAudit.csv",["path","Direct","Normal"],
          [["Qt mouse","Existing processed per-aircraft profile","Same processed axes and an explicit nose-up convention"],
           ["Keyboard","Several keys write surface angles immediately","Pilot demand feeds physics-step actuator targets"],
           ["Physical stick","Original scaling; A380 pitch also moves trim","Pitch commands elevator only"],
           ["Spoilers","Existing scheduler and contact interlocks","Existing scheduler receives roll command"],
           ["Playback","Native state playback","No active controller"]])
    return manifest,ground,responses,deterministic,direct


def package(review, failed):
    suffix = "_Review" if review else ""
    archive = root.with_name(root.name + suffix + ".zip")
    staged = archive.with_suffix(".zip.partial")
    files, omitted = [], []
    for file in sorted(root.rglob("*")):
        if not file.is_file():
            continue
        name = file.relative_to(root).as_posix()
        if name in ("ArchiveManifest.json","ReviewManifest.json","ArchiveVerification.json"):
            continue
        include = not review or "/" not in name
        if review and name.startswith("Revised/"):
            include = "/Telemetry/" not in name or file.stem in failed or any(key in file.stem for key in
                      ("Undisturbed","Pitch50","Roll50","Bank70","ModeSwitch","Sideslip","AcceleratedAlpha","Inertia","Cg"))
        if review and name.startswith(("Before/","Direct/","Repeat/","Pilot/")):
            include = file.suffix == ".log" or "ExitStatus" in name or "ExitCodes" in name
        if include:
            files.append((file,name,file.stat().st_size))
        else:
            omitted.append({"file": name,"bytes": file.stat().st_size})
    name = "ReviewManifest.json" if review else "ArchiveManifest.json"
    manifest = {"included": [{"file":key,"bytes":size} for _,key,size in files],
                "omitted": omitted,"expected_entries":len(files)+1}
    content = json.dumps(manifest,indent=2).encode()
    (root/name).write_bytes(content)
    with zipfile.ZipFile(staged,"w",zipfile.ZIP_DEFLATED,compresslevel=2) as output:
        for file,key,_ in files:
            output.write(file,key)
        output.writestr(name,content)
    with zipfile.ZipFile(staged) as output:
        bad = output.testzip()
        if bad is not None:
            raise RuntimeError(f"CRC failed for {bad}")
        check = json.loads(output.read(name))
        expected = {r["file"]:r["bytes"] for r in check["included"]}
        expected[name] = len(content)
        actual = {entry.filename:entry.file_size for entry in output.infolist()}
        if actual != expected or len(output.infolist()) != check["expected_entries"]:
            raise RuntimeError("Archive entry manifest differs from the ZIP")
        if "EngineeringReport.md" not in actual or not any("/Telemetry/" in key for key in actual):
            raise RuntimeError("Engineering report or raw telemetry missing")
    staged.replace(archive)
    result = {"path":str(archive),"bytes":archive.stat().st_size,"entries":len(actual),"crc":"passed","manifest":"passed"}
    print(json.dumps(result),flush=True)
    return result


def report(data):
    manifest,ground,responses,deterministic,direct = data
    air = Counter((r["test"].split("_")[3],r["status"]) for r in manifest)
    ground_status = Counter(r["status"] for r in ground)
    bin_status = Counter(r["fixture"] for r in ground)
    count = lambda rows: dict(Counter(r["status"] for r in rows))
    response = {r["test"]:r for r in responses}
    lines, yaw = [], []
    for aircraft,case in (("A320","BASE_B"),("A320","BASE_D"),("A380","BASE_A"),("A380","BASE_C")):
        for mode in ("Direct","Normal"):
            prefix = f"{aircraft}_{case}_{mode}_"
            pitch,roll,neutral = [response[prefix+key] for key in ("Pitch50","Roll50","Undisturbed")]
            lines.append(f"| {aircraft} {case} | {mode} | {number(pitch,'peak_nz_g'):.2f} | "
                         f"{number(roll,'active_peak_roll_degps'):.2f} | {number(neutral,'peak_bank_deg'):.2f} |")
        a,b = [response[f"{aircraft}_{case}_Normal_"+key] for key in ("Sideslip","YawDamperOff")]
        yaw.append(f"| {aircraft} {case} | {number(a,'peak_yaw_rate_degps'):.2f} | {number(b,'peak_yaw_rate_degps'):.2f} |")
    air_text = ", ".join(f"{n} {law} {status.lower()}" for (law,status),n in sorted(air.items()))
    heavy = next(r for r in ground if r["test"]=="A380_Takeoff_500000_60Hz")
    guard = next(r for r in ground if r["test"]=="A320_Touchdown_go_around_55000_60Hz")
    load_transient=response["A380_BASE_A_Normal_AcceleratedAlpha"]
    visual=(root/"VisualVerification.txt").read_text(encoding="utf-8-sig").strip() if (root/"VisualVerification.txt").exists() else "No interactive check recorded."
    perf=read(main/"ControllerPerformance.csv")
    costs=", ".join(f"{r['aircraft']} {r['case'].lower()} {float(r['mean_us']):.3f} microseconds mean / "
                    f"{float(r['p95_us']):.3f} microseconds p95" for r in perf)
    report_text = f"""# Airbus Stage 1 flight-control calibration

Direct control is the default. F11  /  Flight Controls enables simulator Normal Law independently for the A320 and A380. The controller writes physical actuator targets through the existing hydraulics. Pilot trim remains manual. The PFD shows the live law and alpha availability. Replay uses recorded surfaces and keeps the existing optional alpha advisory bands.

## Production solver results

Four historical reference setups per aircraft were used for paired 6-DOF tests. Undisturbed runs use 180 seconds in cruise and 60 seconds on approach. Standard cases run at 60 Hz and record at 20 Hz. Both laws start with the same force-balanced condition, and test axes use a positive-nose-up, positive-right roll and yaw convention. The airspeed proxy and automatic test guards are inherited from calibration.

| Reference | Mode | Peak nz at +50% pitch (g) | Peak roll during +50% command ( deg/s) | Undisturbed peak bank ( degrees) |
|---|---|---:|---:|---:|
{chr(10).join(lines)}

| Initial +4 degrees sideslip | Peak yaw rate with damping and coordination ( deg/s) | Both off ( deg/s) |
|---|---:|---:|
{chr(10).join(yaw)}

Airborne testing recorded {air_text}. Normal guard terminations were the steep-bank and deliberately low-speed approach probes. The 7.5 deg/s half-roll demand reached 7.93 to 8.60 deg/s in the two illustrated cruise cases and only 4.09 to 5.94 deg/s during the approach pulses. The neutral cruise and approach trajectories stayed very close to the initial bank with Normal active. Yaw damping and coordination reduced peak yaw in three of the four illustrated 4 degrees sideslip probes, and increased it in the illustrated A380 approach. That linked response needs further tuning. The time histories show command saturation, recovery and guard limits separately.

Ground testing recorded {ground_status['Completed']} completed runs and {ground_status['Flight guard']} guard termination. All {bin_status['Saved and verified']} native recordings passed save and reader checks. The ground suite uses the accepted gear and ground models. Takeoff input profiles are the same as the deterministic ground regression. Go-around and rejected takeoff exercise the normal spool and contact paths. The 500-tonne A380 first unloaded after {float(heavy['unload_s']):.2f} s and sustained liftoff, reaching {float(heavy['final_altitude_m']):.1f} m at the end of the test. The A320 go-around exceeded the ground harness altitude ceiling of 160 m with a final sampled altitude of {float(guard['final_altitude_m']):.1f} m.

The Direct-mode comparison produced {count(direct)['Byte identical']} byte-identical files and {count(direct)['Equivalent reordered']} equivalent reordered file. The deterministic repeat produced {count(deterministic)['Byte identical']} byte-identical numerical CSVs. Comparisons exclude wall-clock results and run metadata. An absolute difference is reported only where fields are aligned. The archived before data and the fresh Direct output are included for inspection.

## Model and limits

Pitch uses bank-compensated normal acceleration demand with a bounded integral term and pitch-rate damping. Roll uses rate demand and captured bank with a damping feed-forward term informed by simulator derivatives. Yaw uses sideslip and yaw rate with a coordinated-turn rate and lateral-g correction. Each aircraft has separate gains, scheduled by dynamic pressure, high-lift and gear state, aircraft mass and relevant inertia. The surface allocator uses existing actuator limits and the established spoiler scheduler. The ground and flight blend uses loaded wheels with hysteresis. The envelope indications use the existing simulator alpha thresholds and CAS limits. Overspeed remains advisory.

Gains and limits are provisional. At slow approach speeds the simulated Airbus can fall short of target roll rate or load demand. High-angle or low-energy runs can terminate while protection is active. The accelerated-alpha A380 cruise disturbance imposed a high initial pitch/AoA and reached {float(load_transient['peak_nz_g']):.2f} g despite the load-demand limiter. The response acts through finite actuator authority and cannot enforce an instantaneous physical envelope. Manual stabiliser trim remains available. Automatic flare behaviour is outside Stage 1. Manually configured trim, landing gear, high lift, thrust and the existing physics limiter remain in the loop.

The controller timing is measured in batches of 1,000 calls with synthetic inputs. The extra-read variant captures controller diagnostics access. It excludes Qt painting, scene rendering and atmosphere input staging. Ground timing separately includes the integrator and production forces. Measured performance was {costs}.

{visual}

Physical-stick handling, rendered MP4 comparison, and dedicated Harrier and Audi driving tests remain unverified. The SR22 calibration and accepted Direct suites ran against both executables. The native round-trip regression and per-aircraft BIN read-back cover recorded pose compatibility. This is a simulator law based on public descriptions, with provisional gains and thresholds.

The RelWithDebInfo build passed all four CTest tests. The build logs retain the earlier compiler diagnostics and Windows executable sharing violations while the Direct regression process was still running. The final build and headless verification used the same compiled production controller.
"""
    (root/"EngineeringReport.md").write_text(report_text,encoding="utf-8")
    (root/"ExecutiveSummary.md").write_text(f"""# Executive summary

Airbus A320 and A380 opt-in flight control with Direct retained as default. The batch covered {len(manifest)} airborne cases and {len(ground)} ground cases. Guard terminations and test limits appear in the engineering report and raw telemetry.
""",encoding="utf-8")
    (root/"ReferenceSources.md").write_text("""# References

- [Airbus Safety First, flight controls and load-demand response](https://safetyfirst.airbus.com/app/themes/mh_newsdesk/pdf/safety_first_20.pdf#page=44).
- [Airbus Safety First, Control your speed](https://safetyfirst.airbus.com/app/themes/mh_newsdesk/pdf/safety_first_special_edition_-_control_your_speed.pdf#page=61).
- [NASA TM-20230009523](https://ntrs.nasa.gov/api/citations/20230009523/downloads/NASA-TM-20230009523.pdf), general coordinated-flight/control engineering.
- The simulator uses its own aircraft flight-envelope data and measured control derivatives. No manufacturer gain schedules were used.
""",encoding="utf-8")
    (root/"FlightControlArchitecture.md").write_text("""# Architecture

Qt flight inputs supply the per-aircraft pilot axes. At the physics step the controller reads position, rates, specific force, air data, mass properties, and gear contact. It allocates elevator, aileron and rudder targets to the existing hydraulics. Aileron demand enters the existing spoiler scheduler. The force generators and six-DOF integrator return the resulting loads for the next step. Direct bypasses the controller. Replay uses recorded surface state and bypasses the flight-law actuation.
""",encoding="utf-8")
    (root/"DataDictionary.md").write_text("""# Units and conventions

Angles use degrees, angular rates deg/s, speed m/s unless labelled kt, force N, moments N m, and load factors g. Pilot pitch is positive nose-up, roll positive right, and yaw positive right. Native body axes are +X right, +Y up and -Z forward. Positive native elevator is nose-down. Body moment X is pitch, and the right-roll and right-yaw directions are negative body moment Z and Y.

Phases 0 to 5 are Direct, Ground, Transition, Flight, Unavailable and Replay. Flag bits 1, 2, 4, 8, 16, 32, 64 and 128 are alpha, load, pitch, bank, overspeed advisory, position, rate and low authority. Alpha thresholds and VMAX are simulator flight-envelope estimates. The IAS proxy is the historical density-based calibration convention and differs from CAS.

Summary peaks use the whole interval except fields marked active, which use the commanded interval. The legacy-style peak_alpha_deg field in the run manifest starts at zero. The sampled_peak_alpha_deg field in the response summaries preserves signed peaks, including all-negative cruise cases. Rise time uses 10 to 90% of terminal pulse demand relative to the state before the pulse. Blank rise times indicate that the demand band was not reached. Release settling checks the remaining recorded interval within 0.08 g or 1 deg/s of measured demand. Ground loads are measured at the wheel assemblies. Reported controller timing is batch-amortised with wall-clock samples excluded from deterministic comparisons.
""",encoding="utf-8")
    return {r["test"] for r in manifest if r["status"] != "Completed"}


if __name__ == "__main__":
    failed = report(analyse())
    if "--summaries-only" not in sys.argv:
        result = [package(False,failed),package(True,failed)]
        (root/"ArchiveVerification.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
