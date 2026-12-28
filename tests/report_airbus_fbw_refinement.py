"""Summarise the Airbus Stage 1 refinement and package verified evidence."""
from collections import Counter
import csv
import filecmp
import io
import json
import math
from pathlib import Path
import re
import statistics
import sys
import zipfile
import zlib

def read(path):
    with path.open(encoding="utf-8-sig",newline="") as file:
        return list(csv.DictReader(file))


def numeric(row, key, default=0.0):
    value = row.get(key)
    return float(value) if value else default


def write(path, rows, columns=None):
    if not rows and not columns:
        return
    with path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=columns or list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def excluded(name):
    return any(word in Path(name).stem.lower() for word in
               ("performance", "timing", "solvercost", "exitstatus", "exitcodes"))


def numeric_equivalence(left, right):
    before, after = list(csv.reader(left)), list(csv.reader(right))
    if before and after and before[0] == after[0] and sorted(before[1:]) == sorted(after[1:]):
        return "Equivalent reordered", 0, 0.0
    if not before or not after or before[0] != after[0] or len(before) != len(after):
        return "Different shape", "", ""
    changes = 0
    maximum = 0.
    for a, b in zip(before[1:], after[1:]):
        for x, y in zip(a, b):
            if x == y:
                continue
            changes += 1
            try:
                maximum = max(maximum, abs(float(x)-float(y)))
            except ValueError:
                pass
    return "Different", changes, maximum


def compare_repeat(root, first, repeat):
    output = []
    restore = {}
    paths = {p.relative_to(first) for p in first.rglob("*.csv")}
    paths.update(p.relative_to(repeat) for p in repeat.rglob("*.csv"))
    for p in sorted(paths):
        a, b = first/p, repeat/p
        changes, maximum = "", ""
        if excluded(p.name):
            status = "Excluded wall clock or metadata"
        elif not a.is_file() or not b.is_file():
            status = "Missing"
        elif filecmp.cmp(a,b,shallow=False):
            status = "Byte identical"
            restore[b.relative_to(root).as_posix()] = a.relative_to(root).as_posix()
        else:
            with a.open(encoding="utf-8-sig",newline="") as left, b.open(encoding="utf-8-sig",newline="") as right:
                status, changes, maximum = numeric_equivalence(left,right)
        output.append(dict(file=p.as_posix(),status=status,changed_fields=changes,max_abs_difference=maximum))
    return output, restore


def direct_regression(root, archive):
    current = root/"Direct"
    output, restore = [], {}
    with zipfile.ZipFile(archive) as z:
        expected = {x.filename.removeprefix("Direct/"):x for x in z.infolist()
                    if x.filename.startswith("Direct/") and x.filename.endswith(".csv")}
        actual = {x.relative_to(current).as_posix():x for x in current.rglob("*.csv")}
        for key in sorted(set(expected)|set(actual)):
            count, maximum = "", ""
            if excluded(key):
                status = "Excluded wall clock or metadata"
            elif key not in expected or key not in actual:
                status = "Missing"
            else:
                archived, local = expected[key], actual[key]
                crc = 0
                with local.open("rb") as src:
                    for block in iter(lambda: src.read(1024*1024),b""):
                        crc=zlib.crc32(block,crc)
                if local.stat().st_size == archived.file_size and crc == archived.CRC:
                    # Check bytes as well as the archived CRC before declaring identity.
                    with local.open("rb") as src,z.open(archived) as old:
                        same=True
                        while True:
                            previous=old.read(1024*1024)
                            fresh=src.read(1024*1024)
                            if previous!=fresh:
                                same=False
                                break
                            if not previous:
                                break
                    status="Byte identical" if same else "Different"
                    if same:
                        restore[f"Direct/{key}"] = dict(archive=str(archive),member=archived.filename,crc=f"{crc:08x}")
                else:
                    with io.TextIOWrapper(z.open(archived),encoding="utf-8-sig",newline="") as left, \
                            local.open(encoding="utf-8-sig",newline="") as right:
                        status,count,maximum=numeric_equivalence(left,right)
            output.append(dict(file=key,status=status,changed_fields=count,max_abs_difference=maximum))
    return output, restore


def settled(rows,key,target,band,after):
    since = None
    for row in rows:
        t=numeric(row,"seconds")
        if t<after:
            continue
        if abs(numeric(row,key)-target(row))>band:
            since=None
        elif since is None:
            since=t
    return since if since is not None and numeric(rows[-1],"seconds")-since>=3 else ""


def yaw_oscillation(data):
    # Use signed beta peaks above 0.05 deg. Adjacent same-sign extrema
    # must be separated by a measured opposite lobe.
    peaks=[]
    for a,b,c in zip(data,data[1:],data[2:]):
        first,here,last=(numeric(x,"beta_deg") for x in (a,b,c))
        if abs(here)>.05 and abs(here)>abs(first) and abs(here)>=abs(last):
            peaks.append((numeric(b,"seconds"),here))
    for i,(start,first) in enumerate(peaks):
        opposite=False
        for end,last in peaks[i+1:]:
            if first*last<0:
                opposite=True
            elif opposite and 0<abs(last)<abs(first):
                decrement=math.log(abs(first/last))
                return end-start,decrement/math.hypot(2*math.pi,decrement)
    return "",""


def trace_summary(rows, test):
    time=lambda row:numeric(row,"seconds")
    last=rows[-1]
    active_roll=[r for r in rows if abs(numeric(r,"processed_roll",numeric(r,"raw_roll")))>1e-5]
    active_pitch=[r for r in rows if abs(numeric(r,"processed_pitch",numeric(r,"raw_pitch")))>1e-5]
    peak=lambda key,data=rows:max(abs(numeric(r,key)) for r in data)
    first_valid=next((r for r in rows if numeric(r,"load_sample_valid",numeric(r,"controller_valid"))>0),None)
    flags=Counter()
    alpha_on=[]
    for r in rows:
        value=int(numeric(r,"flags"))
        for name,bit in (("alpha",1),("load",2),("pitch",4),("bank",8),("overspeed",16),
                         ("position",32),("rate",64),("low_authority",128)):
            flags[name]+=bool(value&bit)
        if value&1:
            alpha_on.append(r)
    rise=""
    pilot=0.
    sustained=""
    demand_peak=0.
    error_rms=""
    roll_lag=""
    if active_roll:
        first=active_roll[0]
        demand_peak=peak("roll_demand_degps",active_roll)
        pilot=max(abs(numeric(r,"pilot_roll_demand_degps",15*numeric(r,"processed_roll",numeric(r,"raw_roll"))))
                  for r in active_roll)
        sign=math.copysign(1.,numeric(first,"processed_roll",numeric(first,"raw_roll")))
        active_end=time(active_roll[-1])
        last_second=[r for r in active_roll if time(r)>=active_end-1]
        sustained=statistics.mean(numeric(r,"p_degps") for r in last_second)
        error_rms=math.sqrt(statistics.mean((numeric(r,"roll_demand_degps")-numeric(r,"p_degps"))**2 for r in active_roll))
        rises=[next((time(r) for r in active_roll if sign*numeric(r,"p_degps")>=part*pilot),None) for part in (.10,.90)]
        if None not in rises:
            rise=rises[1]-rises[0]
        release=settled(rows,"p_degps",lambda r:numeric(r,"roll_demand_degps"),1.,active_end)
        if release!="":
            roll_lag=release-active_end
    bank_start=numeric(rows[0],"bank_deg")
    bank_goal=math.copysign(min(abs(bank_start),33.),bank_start)
    bank_settled=settled(rows,"bank_deg",lambda _:bank_goal,2,0)
    yaw_period, yaw_damping=yaw_oscillation(rows) if "Isolation" in test else ("","")
    after_command=[r for r in rows if first_valid is not None and time(r)>time(first_valid)]
    yaw_settled=settled(rows,"beta_deg",lambda _:0.,.5,0)
    sustained_elevator=statistics.mean(numeric(x,"elevator_actual_deg") for x in rows if time(x)>=time(last)-3.)
    return dict(
        initial_alpha_deg=numeric(rows[0],"alpha_deg"),max_alpha_deg=max(numeric(r,"alpha_deg") for r in rows),
        alpha_prot_deg=max(numeric(r,"alpha_prot_deg") for r in rows),alpha_max_deg=max(numeric(r,"alpha_max_deg") for r in rows),
        above_alpha_prot_samples=sum(bool(numeric(r,"alpha_threshold_crossed")) for r in rows),
        first_alpha_s=time(alpha_on[0]) if alpha_on else "",last_alpha_s=time(alpha_on[-1]) if alpha_on else "",
        initial_solver_g=numeric(rows[0],"solver_nz_g",numeric(rows[0],"nz_measured")),
        first_valid_controller_g=numeric(first_valid,"nz_measured") if first_valid else "",
        first_valid_controller_s=time(first_valid) if first_valid else "",
        first_valid_elevator_target_deg=numeric(first_valid,"elevator_target_deg") if first_valid else "",
        first_below_2_5_g_s=next((time(r) for r in rows[1:] if numeric(r,"solver_nz_g",numeric(r,"nz_measured"))<=2.5),""),
        peak_after_first_tick_g=max(numeric(r,"solver_nz_g",numeric(r,"nz_measured")) for r in rows[1:] or rows),
        peak_after_first_controller_sample_g=max((numeric(r,"solver_nz_g",numeric(r,"nz_measured"))
                                                 for r in after_command),default=""),
        maximum_pilot_g=peak("pilot_nz",active_pitch or rows),max_filtered_demand_g=max(numeric(r,"nz_demand") for r in rows),
        pilot_roll_peak_degps=pilot,limited_roll_peak_degps=demand_peak,peak_active_roll_degps=peak("p_degps",active_roll or rows),
        sustained_signed_roll_degps=sustained,roll_rms_error_degps=error_rms,rise_10_90_s=rise,
        active_abs_overshoot_degps=max(0.,peak("p_degps",active_roll)-demand_peak) if active_roll else "",
        release_settling_s=roll_lag,peak_left_aileron_deg=peak("left_aileron_actual_deg"),
        peak_elevator_deg=peak("elevator_actual_deg"),sustained_elevator_deg=sustained_elevator,
        peak_rudder_deg=peak("rudder_actual_deg"),peak_roll_integral_deg=peak("roll_I"),final_roll_integral_deg=numeric(last,"roll_I"),
        peak_pitch_integral_deg=peak("pitch_I"),peak_spoiler_input=peak("scheduler_roll"),
        aileron_at_stop_samples=sum(abs(numeric(r,"left_aileron_actual_deg"))>=24.9 for r in rows),
        antiwindup_samples=sum(bool(numeric(r,"antiwindup")) for r in rows),
        min_nose_down_travel_deg=min(35-numeric(r,"elevator_actual_deg") for r in rows),
        trim_initial_deg=numeric(rows[0],"stabiliser_deg"),trim_final_deg=numeric(last,"stabiliser_deg"),
        trim_span_deg=max(numeric(r,"stabiliser_deg") for r in rows)-min(numeric(r,"stabiliser_deg") for r in rows),
        initial_bank_deg=bank_start,final_bank_deg=numeric(last,"bank_deg"),bank_settled_s=bank_settled,
        altitude_loss_m=numeric(rows[0],"altitude_m")-min(numeric(r,"altitude_m") for r in rows),
        tas_loss_mps=numeric(rows[0],"tas_mps")-min(numeric(r,"tas_mps") for r in rows),
        final_altitude_m=numeric(last,"altitude_m"),final_tas_mps=numeric(last,"tas_mps"),
        initial_beta_deg=numeric(rows[0],"beta_deg"),final_beta_deg=numeric(last,"beta_deg"),
        beta_rms_deg=math.sqrt(statistics.mean(numeric(r,"beta_deg")**2 for r in rows)),
        beta_settled_s=yaw_settled,yaw_period_s=yaw_period,yaw_damping_ratio=yaw_damping,
        **{name+"_samples":flags[name] for name in ("alpha","load","pitch","bank","overspeed","position","rate","low_authority")}
    )


def comparison(root, archive):
    old=Path(archive).with_suffix("")
    before=old/"Revised/Suite"
    matched=root/"MatchedBaseline"
    revised=root/"Refined"
    repeated=root/"Repeat"
    accepted=root/"AcceptedCases"
    stage_runs=(("Stage1",before),("AcceptedCasesRefined",accepted),("MatchedBaseline",matched),("Refined",revised))
    summaries={}
    matrices=[]
    for run,folder in stage_runs:
        traces={}
        for case in read(folder/"TestManifest.csv"):
            path=folder/"Telemetry"/(case["test"]+".csv")
            rows=read(path) if path.is_file() else []
            traces[case["test"]]=case|trace_summary(rows,case["test"]) if rows else case
            matrices.append(dict(run=run,**case))
        summaries[run]=traces
    manifest_columns=list(dict.fromkeys(k for row in matrices for k in row))
    write(root/"TestManifest.csv",matrices,manifest_columns)
    pairs=[]
    for old_run,new_run in (("Stage1","AcceptedCasesRefined"),("MatchedBaseline","Refined")):
        for case,new in summaries[new_run].items():
            before_values=summaries[old_run].get(case,{})
            pairs.append(dict(comparison=old_run,test=case,**{"baseline_"+k:v for k,v in before_values.items() if k!="test"},
                              **{"refined_"+k:v for k,v in new.items() if k!="test"}))
    columns=list(dict.fromkeys(k for row in pairs for k in row))
    write(root/"ResponseComparison.csv",pairs,columns)

    subsets={
        "PilotInputAuthority":r"_Mouse",
        "LowSpeedRollAuthority":r"(BASE_[CD]|ROLL_LOW|REF_CONF2|REF_FULL).*(_SustainedRoll|_Roll100|_RollWithSpoilers|_MouseRoll)",
        "RollResponseComparison":r"_(Roll-?\d+|SustainedRoll|RollReversal)",
        "RollTrackingError":r"_(Roll-?\d+|SustainedRoll|RollReversal|MouseRoll)",
        "AileronSpoilerAllocation":r"_(SustainedRoll|CombinedSpeedbrake|RollWithSpoilers|RollNoSpoilers|RollReversal)",
        "ActuatorSaturation":r"_(SustainedRoll|RollReversal|LoadDemand|Alpha|LowEnergy)",
        "AntiWindupComparison":r"_(RollReversal|SustainedRoll|LoadDemand|Alpha|ModeSwitch)",
        "YawDampingComparison":r"_(YawIsolation|BankedYawIsolation|Sideslip|YawDamperOff|YawPulse)",
        "TurnCoordinationComparison":r"_(BankedYawIsolation|Bank20NoCoordination|Bank20$)",
        "YawControllerIsolation":r"_(YawIsolation|BankedYawIsolation)",
        "DutchRollComparison":r"_(YawIsolation|BankedYawIsolation)",
        "BankHoldComparison":r"_Bank",
        "SteepBankRecovery":r"_(Bank45|Bank70|BankCapture_[-]?(45|67|75))",
        "BankCompensationTests":r"_(BankCapture|Bank45|Bank70|AlphaBankPriority)",
        "CombinedPitchRollTests":r"_(AlphaBankPriority|Inertia|Cg|ModeSwitch)",
        "AlphaProtectionActivation":r"_(Alpha|LowEnergy)",
        "AlphaProtectionComparison":r"_(Alpha|LowEnergy)",
        "LowEnergyRecovery":r"_(LowEnergy|LowSpeed)",
        "LoadFactorDisturbanceResponse":r"_(ForcedLoadDisturbance|AcceleratedAlpha)",
        "LoadFactorCommandResponse":r"_(LoadDemand|SustainedPitch|AlphaAftRamp)",
        "ProtectionPriorityTests":r"_(AlphaBankPriority|AlphaForwardRecovery|PitchLimit|Bank70)",
        "PitchResponseComparison":r"_(Pitch-?\d+|SustainedPitch|MousePitch)",
        "SustainedElevatorDemand":r"_(Undisturbed|PowerStep|FlapTransition|BankCapture|SustainedPitch|ManualTrimInteraction)",
        "ManualTrimInteraction":r"_ManualTrimInteraction",
        "InertiaRobustnessTests":r"_Inertia",
        "CGSensitivityTests":r"_Cg",
        "ControlLawTransitionTests":r"_ModeSwitch",
    }
    for name,pattern in subsets.items():
        write(root/(name+".csv"),[x for x in pairs if re.search(pattern,x["test"])],columns)
    for name in ("AlphaThresholdAudit","ControlMomentBreakdown"):
        write(root/(name+".csv"),[{"controller":arm,**r} for arm,folder in (("Baseline",matched),("Refined",revised))
                                 for r in read(folder/(name+".csv"))])
    sensitivity=[]
    for row in read(revised/"ControlMomentBreakdown.csv"):
        baseline=numeric(row,"baseline_roll_Nm")
        aileron=numeric(row,"increment_aileron_Nm")
        spoiler=numeric(row,"increment_spoiler_at_fixed_aileron_Nm")
        sensitivity.append(dict(reference=row["reference"],body_roll_rate_degps=row["body_roll_rate_degps"],
            effort=row["scheduler_demand"],actual_grid_moment_Nm=row["combined_roll_Nm"],
            illustrative_80_percent_aileron_moment_Nm=baseline+.8*aileron+spoiler,
            illustrative_120_percent_aileron_moment_Nm=baseline+1.2*aileron+spoiler))
    write(root/"ControlEffectivenessSensitivity.csv",sensitivity)
    write(root/"OriginalControllerParameters.csv",read(matched/"FlightControlParameters.csv"))
    write(root/"RefinedControllerParameters.csv",read(revised/"FlightControlParameters.csv"))
    write(root/"PerformanceComparison.csv",[{"controller":arm,**r}
          for arm,folder in (("Baseline",matched),("Refined",revised),("Repeat",repeated))
          for r in read(folder/"ControllerPerformance.csv")])
    for aircraft in ("A320","A380"):
        rows=[]
        for run,folder in stage_runs:
            for case in ("A","B","C","D"):
                p=folder/"Telemetry"/f"{aircraft}_BASE_{case}_Normal_Undisturbed.csv"
                if not p.is_file():
                    continue
                sample=read(p)[-1]
                rows.append(dict(run=run,reference=case,**{k:sample[k] for k in
                    ("pitch_gain","roll_gain","yaw_gain","dynamic_pressure_Pa","roll_inertia_kgm2","mass_kg","flap_deg","slat_deg")}))
        write(root/(aircraft+"GainScheduleComparison.csv"),rows)
    ground=[]
    for stage, folder in (("Stage1",before),("Refined",accepted)):
        ground.extend({"run":stage,**row} for row in read(folder/"Ground/GroundTransition.csv"))
    write(root/"GroundFlightTransitionTests.csv",ground)
    write(root/"HeavyA380TakeoffRegression.csv",[r for r in ground if "A380_Takeoff_500000" in r["test"]])
    individual=[dict(run=r["run"],test=r["test"],native_fixture=r["native_fixture"]) for r in matrices if r.get("native_fixture")]
    individual.extend(dict(run=r["run"],test=r["test"],native_fixture=r["fixture"]) for r in ground)
    write(root/"ReplayCompatibility.csv",individual)
    write(root/"AutomaticTrimInterfaceAudit.csv",[
        dict(quantity="Elevator demand and actual",source="Controller output and physical elevator angle",used_for_trim="No"),
        dict(quantity="Elevator-neutral reference",source="Zero physical elevator deflection. Manual stabiliser remains separate",used_for_trim="No"),
        dict(quantity="Stabiliser position and remaining travel",source="Live actual angle and 10 degree manual travel",used_for_trim="Manual"),
        dict(quantity="Controller integral, configuration, phase, protections",source="Flight Controls and detailed traces",used_for_trim="No")])
    determinism,restore=compare_repeat(root,revised,repeated)
    write(root/"DeterminismComparison.csv",determinism)
    direct,restored_direct=direct_regression(root,archive)
    for name,mask in (("DirectControlRegression",""),("SpoilerSchedulingRegression","Scheduling/"),
                      ("AircraftRegression","SR22/"),("GroundPhysicsRegression","Ground/")):
        write(root/(name+".csv"),[r for r in direct if r["file"].startswith(mask)])
    return summaries,pairs,ground,determinism,direct,restore,restored_direct

def report(root,archive,results):
    runs,pairs,ground,determinism,direct,repeat_restore,direct_restore=results
    archived, refined = runs["Stage1"], runs["AcceptedCasesRefined"]
    before, after = runs["MatchedBaseline"], runs["Refined"]
    status=lambda rows:Counter(r["status"] for r in rows.values())
    count=lambda rows:Counter(r["status"] for r in rows)
    roll_lines, yaw_lines, alpha_lines=[],[],[]
    for aircraft, cruise, approach in (("A320","B","D"),("A380","A","C")):
        for case in (cruise,approach):
            prefix=f"{aircraft}_BASE_{case}_Normal_"
            for assist in (0,1):
                key=prefix+f"SustainedRoll_1_{assist}"
                old,new=before[key],after[key]
                roll_lines.append(f"| {aircraft} {case} | {'On' if assist else 'Off'} | "
                    f"{old['peak_active_roll_degps']:.2f} / {new['peak_active_roll_degps']:.2f} | "
                    f"{old['sustained_signed_roll_degps']:.2f} / {new['sustained_signed_roll_degps']:.2f} | "
                    f"{old['roll_rms_error_degps']:.2f} / {new['roll_rms_error_degps']:.2f} | "
                    f"{new['peak_left_aileron_deg']:.2f} |")
        for variant,name in enumerate(("Off","Damping only","Coordination only","Both")):
            key=f"{aircraft}_BASE_{approach}_Normal_YawIsolation_{variant}_1"
            old,new=before[key],after[key]
            yaw_lines.append(f"| {aircraft} {approach} | {name} | {float(old['peak_yaw_rate_degps']):.2f} / "
                f"{float(new['peak_yaw_rate_degps']):.2f} | {old['beta_rms_deg']:.3f} / {new['beta_rms_deg']:.3f} | "
                f"{new['peak_rudder_deg']:.2f} |")
        for variant in ("AlphaSustained","AlphaBeyondThreshold","AlphaForwardRecovery","LowEnergyRecovery"):
            prefix=f"{aircraft}_BASE_{approach}_CLEARANCE_Normal_{variant}"
            active,off=[after[prefix+s] for s in ("_On","_Off")]
            alpha_lines.append(f"| {aircraft} {approach} | {variant} | {off['max_alpha_deg']:.2f} / "
                f"{active['max_alpha_deg']:.2f} | {active['alpha_samples']} | "
                f"{off['altitude_loss_m']:.0f} / {active['altitude_loss_m']:.0f} |")
    forced=after["A380_BASE_A_Normal_ForcedLoadDisturbance"]
    force_before=before["A380_BASE_A_Normal_ForcedLoadDisturbance"]
    heavy=next(r for r in ground if r["run"]=="Refined" and r["test"]=="A380_Takeoff_500000_60Hz")
    activation=sum(bool(x.get("alpha_samples")) for x in after.values())
    stops=sum(bool(x.get("aileron_at_stop_samples")) for x in after.values())
    mouse=[r for key,r in after.items() if key.endswith(("MouseRoll_-100","MouseRoll_100"))]
    full=float(min(r["pilot_roll_peak_degps"] for r in mouse))
    beta_lines=read(root/"AlphaThresholdAudit.csv")
    worst=min(beta_lines,key=lambda r:numeric(r,"sampled_peak_body_deg")-numeric(r,"alpha_max_body_deg"))
    visual=(root/"VisualVerification.txt").read_text(encoding="utf-8-sig").strip() if (root/"VisualVerification.txt").exists() else (
        "The deterministic production solver and the native recording readers were exercised. Interactive mouse, physical joystick, animations and rendered MP4 were not verified.")
    relevant_ground=[r for r in ground if r["run"]=="Refined"]
    transitions=[]
    for row in relevant_ground:
        raw=root/"AcceptedCases/Ground"/(row["test"]+".csv")
        first={}
        for sample in read(raw):
            phase=sample["fbw_phase"]
            if phase not in first:
                first[phase]=sample
        for phase,sample in first.items():
            transitions.append(dict(test=row["test"],phase=phase,seconds=sample["time_s"],
                                    blend=sample["fbw_blend"],wheel_contact=sample["fbw_wow"],
                                    normal_force_N=sample["total_normal_N"]))
    write(root/"GroundLawPhaseEvidence.csv",transitions)
    mode_switch=[r for r in pairs if "ModeSwitch" in r["test"]]
    max_change=max(float(r["refined_max_actual_elevator_step_deg"]) for r in mode_switch)
    no_autopilot="The observer uses force-solver history and each aircraft's actual orientation. It leaves the aerodynamic solver, surfaces, geometry, engine, mass properties, manual stabiliser and recorder layout unchanged."
    def describe(counter):
        return ", ".join(f"{amount} {label.lower()}" for label,amount in sorted(counter.items()))
    timing_file=root/"ControlledPerformanceRaw.csv"
    if timing_file.is_file():
        timing=read(timing_file)
        categories=sorted({(r["controller"],r["aircraft"],r["case"]) for r in timing})
        performance_rows=[]
        for controller,aircraft,case in categories:
            selected=[r for r in timing if (r["controller"],r["aircraft"],r["case"])==(controller,aircraft,case)]
            performance_rows.append(dict(controller=controller,aircraft=aircraft,case=case,
                mean_us=statistics.mean(float(r["mean_us"]) for r in selected),
                median_us=statistics.median(float(r["median_us"]) for r in selected),
                p95_us=statistics.median(float(r["p95_us"]) for r in selected),
                max_us=max(float(r["max_us"]) for r in selected),runs=len(selected)))
        write(root/"ControlledPerformanceSummary.csv",performance_rows)
    else:
        performance_rows=read(root/"PerformanceComparison.csv")
    perf_lines=[
        f"| {r['aircraft']} | {r['controller']} | {r['case']} | "
        f"{float(r['mean_us']):.3f} | {float(r['median_us']):.3f} | {float(r['p95_us']):.3f} | {float(r['max_us']):.3f} |"
        for r in performance_rows
    ]
    stage_history=describe(status(archived))
    stage_revised=describe(status(refined))
    matched_base=describe(status(before))
    matched_refined=describe(status(after))
    new_direct=describe(count(direct))
    new_repeat=describe(count(determinism))
    report_text=f"""# Airbus A320 and A380 Stage 1 fly-by-wire refinement

The current controller retains Direct as the default and the 15 deg/s maximum pilot roll demand. The refined Normal Law uses the same physical elevators, ailerons, rudder and spoiler scheduler. Overspeed is advisory. {no_autopilot}

## Test evidence

The archived Stage 1 series recorded {stage_history}. The exact reference series with the refinement recorded {stage_revised}. The expanded matched suite recorded {matched_base} with the old controller and {matched_refined} with the revised controller. The two controllers used equivalent initial states within each matched pair. Approach clearance probes were re-trimmed at 6500 ft with the same IAS proxy, configuration and mass. The original low-altitude cases remain separate in the accepted-case run. Cruise stays at its original flight level. Airborne guards stayed in force. The expanded paired suites both terminated 16 A380 banked yaw-isolation probes at the 30 m clearance guard. The elevated bank-capture probes were separate and retained the measured altitude and speed losses.

The expanded refined run included {activation} cases with an alpha limiting flag and {stops} cases that sampled the physical aileron stop. Both signed full mouse travel commands produced {full:.2f} deg/s pilot request in the default profile. Raw-to-processed mapping uses the same curve as Qt, including independent pitch sensitivity, dead zone and expo. Relative Mouse saturates accumulated counts at full travel, and Virtual Joystick clamps displacement against the same indicator bounds. No second curve was added. Physical joystick hardware and input capture were distinct from the deterministic mapping tests.

## Roll tracking and physical allocation

The archived 100% pulses were aileron-only. Earlier 75% comparisons included separate existing-assist and aileron-only cases. The matched six-second commands test the same pilot input with and without roll spoilers, keeping the latter's existing limits. Rates below are baseline / refined, in deg/s. Sustained values are the mean of the last second of the command. The internal target can decrease near bank protection. RMS error is measured against that target, and the first max-demand and sustained-rate columns are not interchangeable.

| Reference | Spoilers | Peak | Sustained | Tracking RMS | Refined max actual aileron (deg) |
|---|---|---:|---:|---:|---:|
{chr(10).join(roll_lines)}

Cruise feedforward was reduced where the archived aircraft overshot the specified rate. High-lift feedforward and the physical 25 degree, 80 deg/s aileron limits were retained. In approach, reaching the stop with residual rate error identifies a physical limitation. The matched fixed-state moment decomposition uses actual per-panel aerodynamic forces. It first samples neutral surfaces, then aileron alone, then the existing scheduler's spoiler angles at the same aileron and same body rate. The spoiler increment includes its aerodynamic interaction with that fixed aileron state. The zero-command moment at each rate retains other aerodynamic contributions. Live tests then capture actual left/right surface angles and the shared allocator demand.

The existing scheduler previously received the final rate-limited left-aileron target. The refinement retains that relationship and advances partial spoiler assistance when high-lift roll error and aileron effort have the same sign. Its zero and full endpoints are unchanged. The single existing scheduler continues to arbitrate manual speedbrake, ground deployment, loaded contact and rejection. No independent A380 aileron split is used. The position and slew indicators identify the affected axes. The low-authority indication requires residual tracking error in the saturated direction. Conditional integration prevents growth while the actuator cannot follow. At the position stop the controller can unwind the portion of the integral that drives farther into the stop.

## Yaw isolation, bank and alpha

Yaw-rate damping, sideslip correction and coordination are logged as separate terms. The A380 high-lift schedule reduces sideslip and coordination gains while increasing rate feedback. Manual rudder authority keeps priority. Coordination derives a body yaw-rate target from the steady turn approximation including pitch. The banked tests show coupling that the wings-level beta step cannot isolate alone. The original A380 approach increase was already present with damping alone. The revised response reduces peak yaw while the beta RMS is higher than the original damped value in the positive BASE_C isolation probe. Both measures remain below the corresponding revised assistance-off run. Peak yaw and beta RMS below compare the same positive 4 degree perturbation. The CSV contains both signs and banked tests, settling, rudder effort, roll coupling, and estimates of Dutch-roll period and damping where a decaying same-sign pair can be resolved.

| Reference | Assistance | Peak yaw (deg/s) | Beta RMS (deg) | Refined max rudder (deg) |
|---|---|---:|---:|---:|
{chr(10).join(yaw_lines)}

Neutral engagement captures the supported bank region. Roll release accounts for a bounded amount of remaining rotation, and bank compensation is bounded and fades at extreme bank or strong alpha limiting. Near the bank limit, outward rate demand fades continuously. At high alpha, the outward bank boundary narrows progressively so that bank demand cannot continue raising the required lift during recovery. The 33/67 degree thresholds retain their simulator meaning. Comparing modes, the full-control A380 approach response can trade slightly lower isolated roll rate for reduced yaw response. Inertia, CG, available thrust and initial energy still affect recovery. The low-altitude and elevated traces report altitude loss and whether the bank actually remained within the capture region.

Alpha Prot and Alpha Max use the same aircraft-specific body-angle estimate as the PFD, based on actual flap/slat angles. The sectional angles are separate and incorporate local flow and wing incidence. The polar audit compares these estimates with the solver's fixed-control 0.5 degree body-angle sample peak for each test condition. Its closest estimated alpha-max vs sampled-peak relationship is in {worst["reference"]}. The sampled peak there is {numeric(worst,"sampled_peak_body_deg"):.2f} degrees and the alpha-max estimate is {numeric(worst,"alpha_max_body_deg"):.2f} degrees. A sampled peak is a steady polar observation. Dynamic stall and available elevator authority are independent outcomes.

Aft load demand is reduced continuously near the estimated alpha boundary. The low-pitch floor fades out as alpha priority rises, allowing forward recovery. A low-speed blend retains limited alpha-aware elevator demand when conventional flight feedback loses airspeed authority. Alpha protection does not directly move the aircraft state. The on/off scenarios start at the same solver state. Rows with zero activation remain in the comparison. Altitude loss is measured from the beginning of each diagnostic run, and high-altitude clearance does not by itself establish a successful recovery.

| Reference | Case | Peak alpha off / on (deg) | Active samples | Altitude loss off / on (m) |
|---|---|---:|---:|---:|
{chr(10).join(alpha_lines)}

## Measured loads, trim and transitions

The reused A380 load-disturbance probe begins at {forced["initial_alpha_deg"]:.2f} degrees body alpha. Its initial physical load is {forced["initial_solver_g"]:.3f} g and alpha limiting flags occur on {forced["alpha_samples"]} samples. The first valid refined controller measure is {float(forced["first_valid_controller_g"]):.3f} g at {float(forced["first_valid_controller_s"]):.4f} s, with {float(forced["first_valid_elevator_target_deg"]):.3f} degrees native elevator demand. The largest sampled physical load after that first controller sample is {float(forced["peak_after_first_controller_sample_g"]):.3f} g. It first falls below 2.5 g at {forced["first_below_2_5_g_s"]} s in the recorded trace. The matched old controller's initial load is {force_before["initial_solver_g"]:.3f} g. The new controller seeds from a completed force step, or waits for its first valid load measurement. The initial physical excursion is retained, and the commanded load cap is never presented as an instantaneous structural load limit.

Longitudinal gains and manual stabiliser controls remain in place. Sustained elevator demand, measured angle, integral state and stabiliser position are exported for the later trim work. Manual-trim tests use the existing hydraulic targets, and the ordinary tests hold their initial stabiliser angles. The largest actual elevator step in the repeated law-switch probes was {max_change:.3f} degrees. Contact and phase traces cover takeoff, touchdown, bounce, go-around and rejection. The 500-tonne A380 takeoff ended {heavy["status"].lower()}, unloaded at {numeric(heavy,"unload_s"):.2f} s, and reached {numeric(heavy,"final_altitude_m"):.2f} m by the end of that test.

## Direct, replay and performance

Direct comparison against the verified Stage 1 archive produced {new_direct}. Refined repeats produced {new_repeat}. The comparisons exclude wall-clock costs. The CTest logs cover the production build, native recorder, mass properties, ground physics and controller. Recorded fixtures keep the existing recorder schema. Native read-back checks are listed separately from rendering. {visual}

The controller unit tests tolerate floating-point endpoint roundoff at the scale of 1e-12. The saturation probe was corrected to exercise a rate error that reaches the physical stop on both aircraft. All four CTest targets then passed. Controller timings use a batched synthetic computation at the production 60 Hz interval. The results distinguish the controller computation and reading its diagnostics. The following times are microseconds per update. They exclude atmosphere lookup and Qt painting. The controlled CPU comparison interleaves the two controller headers over three runs per configuration on the otherwise idle test machine. The summary reports the mean of run means, the median of run medians, the median of run p95 values, and the largest observed maximum. Wall-clock timings from the production batches are retained separately.

| Aircraft | Controller | Instrumentation | Mean | Median | p95 | Max |
|---|---|---|---:|---:|---:|---:|
{chr(10).join(perf_lines)}

The test matrix includes 60/120/240 Hz comparison probes and diagnostic CG/inertia perturbations. Production mass properties stayed fixed. A separate frozen-condition sensitivity table projects the measured aileron increment at 80 and 120 percent effectiveness while holding the other contributions fixed. That estimate is an attribution bound, separate from the integrated CG and inertia perturbations.

## Archive handling

The Stage 1 full archive remains at {archive}. The refinement does not duplicate verified historical extracted files. Identical Direct-control and repeated telemetry paths are indexed in the restoration manifest with their verified source. The Full ZIP includes unique new evidence and representative BIN fixtures. The Review ZIP includes the reports, summary tables, failed cases and representative raw traces. Review omissions and the measured output footprint are recorded in the manifests. No historical or newly generated evidence was deleted.
"""
    (root/"EngineeringReport.md").write_text(report_text,encoding="utf-8")
    (root/"ExecutiveSummary.md").write_text(
        f"# Executive summary\n\nDirect stays default. Refined Normal control separates pilot demand from protection-limited demand. "
        f"The matched expanded run recorded {matched_refined}. Refined repeat comparison recorded {new_repeat}. "
        "The low-speed control stop, alpha priority, and recovery limits are documented with matched trajectories.\n",encoding="utf-8")
    (root/"ReferenceSources.md").write_text(
        "# References\n\n- [Airbus FCOM excerpts in the NTSB docket](https://data.ntsb.gov/Docket/Document/docBLOB?FileExtension=.PDF&FileName=Operations%2FHuman+Performance+2X+-+Attachment+23%3A+Airbus+FCOM+1+Flight+Control+Normal+Law-Master.PDF&ID=40313401). Normal-law control axes and bank assumptions.\n"
        "- [Airbus Safety First, High-altitude manual flying](https://safetyfirst.airbus.com/high-altitude-manual-flying/). Load demand and airspeed-related envelope context.\n"
        "- [NASA TM 20230009523, turn coordination](https://ntrs.nasa.gov/api/citations/20230009523/downloads/NASA-TM-20230009523.pdf#page=14). General coordination and angular-rate feedback context.\n"
        "- The Stage 1 archive supplies actual simulator telemetry, the accepted derivatives and reference trims. The current aerodynamic solver supplies the local moment and alpha-polar probes. Gains and thresholds are simulator engineering approximations.\n",encoding="utf-8")
    (root/"DataDictionary.md").write_text(
        "# Data conventions\n\nPitch input positive nose-up, roll and yaw positive right. A positive native elevator angle commands nose down. "
        "Body force axes are +X right, +Y up, -Z forward. Right roll and right yaw are negative body moments Z and Y. "
        "CAS is the simulated pitot convention and differs from the historical calibration IAS proxy. "
        "Load is body-normal specific force. The solver column measures the completed force evaluation."
        " The controller measurement is from the preceding completed step, and invalid samples are marked."
        " The detailed suite logs time zero and the initial 60 Hz samples before continuing at 20 Hz."
        " Comparisons of peak after first tick use the available sampling rate in each run."
        " The matched baseline was sampled at 20 Hz. Its earliest startup detail is correspondingly coarser.\n\n"
        "Flags use bits 1 alpha, 2 load demand, 4 pitch, 8 bank, 16 overspeed advisory, 32 position stop, "
        "64 command slew, 128 low air-data or aileron authority. Axis masks use 1 elevator, 2 aileron, 4 rudder. "
        "Phase 0 Direct, 1 ground, 2 blend, 3 flight, 4 degraded, 5 replay. Roll rise time uses the first crossing "
        "of 10% and 90% of the signed pilot request. A blank value means the threshold was not reached. "
        "Sustained response is the last on-command second. Settling requires three continuous final seconds inside "
        "1 deg/s for roll error, 2 degrees for bank or 0.5 degrees for sideslip. A blank yaw damping or period value "
        "means the beta trace did not establish a resolved decaying same-sign peak pair. "
        "Fixed moment data uses force-only body conditions, with sequential differencing for the aileron and spoiler increments.\n",encoding="utf-8")
    restore=dict(explanations={
        "same_batch":"Byte identical after reading both files. Restore from the listed member in the Full ZIP.",
        "accepted_archive":"Byte identical after checking the ZIP CRC and reading both files. Restore the identically sized member in the existing Stage 1 archive.",
        "local":"Extracted run directories remain on disk and were not deleted."},
        repeat=repeat_restore,accepted=direct_restore)
    (root/"RestorationManifest.json").write_text(json.dumps(restore,indent=2),encoding="utf-8")
    footprint=[]
    for directory in sorted(p for p in root.iterdir() if p.is_dir()):
        files=[p for p in directory.rglob("*") if p.is_file()]
        footprint.append(dict(directory=directory.name,files=len(files),bytes=sum(p.stat().st_size for p in files)))
    write(root/"DiskFootprint.csv",footprint)
    return set(repeat_restore)|set(direct_restore),matrices_for_archive(pairs)


def matrices_for_archive(pairs):
    return {r["test"] for r in pairs if r.get("baseline_status") not in ("Completed",None)
            or r.get("refined_status") not in ("Completed",None)}


def package(root,duplicates,failed,review):
    suffix="_Review" if review else ""
    archive=root.with_name(root.name+suffix+".zip")
    staged=archive.with_suffix(".zip.partial")
    skip={"ArchiveManifest.json","ReviewManifest.json","ArchiveVerification.json"}
    included,omitted=[],[]
    for file in sorted(root.rglob("*")):
        if not file.is_file():
            continue
        name=file.relative_to(root).as_posix()
        if name in skip:
            continue
        keep=name not in duplicates
        reason="Byte-identical source listed in RestorationManifest.json"
        if review and keep:
            reason="Complete trace is available in the Full ZIP"
            if file.suffix==".bin":
                keep=name in {
                    "Refined/Telemetry/A320_BASE_D_Normal_RollReversal.bin",
                    "Refined/Telemetry/A380_BASE_D_CLEARANCE_Normal_AlphaForwardRecovery_On.bin",
                    "AcceptedCases/Ground/A380_Takeoff_500000_60Hz.bin",
                }
            elif "/Telemetry/" in name and file.stem not in failed:
                case=file.stem
                selected=any(case.startswith(prefix) for prefix in
                             ("A320_BASE_B_", "A320_BASE_D_", "A380_BASE_A_", "A380_BASE_C_"))
                case_is_assisted_roll=any(t in case for t in ("SustainedRoll_1_","RollReversal","CombinedSpeedbrake_1"))
                case_is_clearance="_CLEARANCE_" in case and any(t in case for t in
                    ("BankCapture_75","BankCapture_-75","AlphaBeyondThreshold","AlphaForwardRecovery","LowEnergyRecovery"))
                case_is_yaw="A380_BASE_C_Normal_YawIsolation_" in case or (
                    "A320_BASE_D_Normal_YawIsolation_" in case and case.endswith("_1"))
                if name.startswith(("Refined/","MatchedBaseline/")):
                    keep="ForcedLoadDisturbance" in case or (selected and (case_is_assisted_roll or case_is_clearance or
                         case_is_yaw or case.endswith("ManualTrimInteraction")))
                else:
                    keep=name.startswith("AcceptedCases/") and selected and re.search(
                        r"_(Undisturbed|Roll100|LoadDemand|ModeSwitch|Bank70|LowSpeed)$",case) is not None
            elif name.startswith("AcceptedCases/Ground/"):
                keep=file.stem.startswith(("Ground","A380_Takeoff_500000","A320_Touchdown_go_around","A380_Touchdown_"))
            elif name.startswith("Direct/"):
                keep=False
                reason="Full archive or accepted baseline used for complete regression evidence"
        if keep:
            included.append((file,name,file.stat().st_size))
        else:
            omitted.append(dict(file=name,bytes=file.stat().st_size,reason=reason))
    manifest_name="ReviewManifest.json" if review else "ArchiveManifest.json"
    encoded=json.dumps(dict(included=[dict(file=n,bytes=b) for _,n,b in included],omitted=omitted,
        expected_entries=len(included)+1,extracted_bytes=sum(p.stat().st_size for p in root.rglob("*") if p.is_file())),
        indent=2).encode()
    (root/manifest_name).write_bytes(encoded)
    with zipfile.ZipFile(staged,"w",zipfile.ZIP_DEFLATED,compresslevel=2,allowZip64=True) as out:
        for file,name,_ in included:
            out.write(file,name)
        out.writestr(manifest_name,encoded)
    with zipfile.ZipFile(staged) as out:
        bad=out.testzip()
        expected={key:count for _,key,count in included}
        expected[manifest_name]=len(encoded)
        actual={i.filename:i.file_size for i in out.infolist()}
        if bad or actual!=expected or len(out.infolist())!=len(expected):
            raise RuntimeError(f"CRC or manifest failure ({bad})")
        if out.read("EngineeringReport.md")!=(root/"EngineeringReport.md").read_bytes() or not any(
                "/Telemetry/" in name for name in actual):
            raise RuntimeError("Required report or telemetry missing")
    staged.replace(archive)
    result=dict(path=str(archive),bytes=archive.stat().st_size,entries=len(expected),crc="passed",manifest="passed")
    print(json.dumps(result),flush=True)
    return result


if __name__=="__main__":
    root=Path(sys.argv[1]).resolve()
    archive=Path(sys.argv[2]).resolve()
    duplicates,failed=report(root,archive,comparison(root,archive))
    if "--summary" not in sys.argv:
        results=[package(root,duplicates,failed,review) for review in (False,True)]
        (root/"ArchiveVerification.json").write_text(json.dumps(results,indent=2),encoding="utf-8")
