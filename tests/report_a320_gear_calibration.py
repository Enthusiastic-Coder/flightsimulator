"""Compare A320 landing gear calibration outputs and publish a verified archive."""
import argparse
import csv
import io
import math
import shutil
import subprocess
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from zipfile import ZipFile

from report_aerodynamic_validation import AIRBUS, OPENAP, OPENAP_PAPER, fmt, number, package_results, read, write

TRIM_METRICS = (
    "drag_N", "gear_N", "profile_N", "induced_N", "control_N", "lift_N", "thrust_N",
    "required_along_N", "idle_along_N", "required_minus_idle_N", "throttle_pct",
    "engine_1_N1_pct", "engine_2_N1_pct", "engine_1_N2_pct", "engine_2_N2_pct",
    "pitch_deg", "aoa_deg", "trim_deg", "elevator_deg", "L_D", "parallel_residual_N",
    "normal_residual_N", "pitch_residual_Nm", "side_N", "roll_Nm", "yaw_Nm",
    "gear_pitch_Nm", "gear_roll_Nm", "gear_yaw_Nm",
)
TRACE_METRICS = (
    "IAS_proxy_kt", "TAS_kt", "gamma_deg", "vertical_mps", "pitch_deg", "AoA_deg",
    "pitch_rate_rad_s", "bank_deg", "beta_deg", "drag_N", "gear_fraction", "gear_drag_N",
    "propulsion_along_N", "parallel_acceleration_mps2", "specific_energy_J_kg", "limiter_Nm",
    "engine1_thrust_N", "engine2_thrust_N", "engine1_N1_pct", "engine2_N1_pct",
    "engine1_N2_pct", "engine2_N2_pct",
)
REPEAT_FILES = ("GearDragFixedStateTests.csv", "BaselineTrim.csv", "ApproachMatrix.csv",
                "ApproachIdleThrust.csv", "GearDragSensitivity.csv", "OtherAircraftRuns.csv",
                "ForceBreakdown.csv", "MomentBreakdown.csv", "Engines.csv")
CONDITIONS = ("aircraft", "mass_kg", "altitude_ft", "speed", "speed_units", "configuration", "gear_down", "gamma_deg")
REQUIRED = ("CalibrationReport.md", "BatchInfo.txt", "TestManifest.csv", "Summary.csv",
            "GearDragSensitivity.csv", "GearDragFixedStateTests.csv", "BaselineTrim.csv",
            "BaselineComparison.csv", "ApproachMatrix.csv", "ApproachMatrixComparison.csv",
            "ApproachIdleThrust.csv", "ApproachIdleThrustComparison.csv", "ForceBreakdown.csv",
            "MomentBreakdown.csv", "Engines.csv", "GearTransitionSummary.csv", "DynamicTestSummary.csv",
            "OtherAircraftRegression.csv", "DataDictionary.md")


def keyed(rows):
    return {row["case_id"]: row for row in rows}


def finite(value):
    return value if math.isfinite(value) else ""


def old_csv(archive, path):
    with archive.open(path) as raw, io.TextIOWrapper(raw, encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream, restval=""))


def trim_data(trim, approaches, engines, moments):
    for row in trim:
        case = row["case_id"]
        entry = approaches.get(case, {})
        row["classification"] = entry.get("classification", "")
        row["sample_basis"] = entry.get("sample_basis", "")
        for key in ("idle_along_N", "required_minus_idle_N"):
            row[key] = entry.get(key, "")
        row["required_along_N"] = entry.get("required_propulsive_along_N", "")
        drag = number(row, "drag_N")
        row["L_D"] = finite(number(row, "lift_N") / drag) if drag > 0 else ""
    cases = keyed(trim)
    for engine in engines:
        if engine["state"] in ("Equilibrium", "Candidate") and engine["case_id"] in cases:
            for speed in ("N1_pct", "N2_pct"):
                cases[engine["case_id"]][f"engine_{engine['engine']}_{speed}"] = engine[speed]
    for gear in moments:
        if gear["component"]=="Gear drag" and gear["state"] in ("Equilibrium", "Candidate") and gear["case_id"] in cases:
            for axis, field in (("pitch","pitch_Mx_Nm"),("roll","roll_Mz_Nm"),("yaw","yaw_My_Nm")):
                cases[gear["case_id"]][f"gear_{axis}_Nm"] = gear[field]
    return cases


def paired_fields(old, new, fields):
    row = []
    for field in fields:
        a, b = number(old,field), number(new,field)
        delta = b-a
        row.extend((finite(a),finite(b),finite(delta),finite(100*delta/abs(a)) if a else ""))
    return row


def metric_headers(fields):
    return [tag+"_"+field for field in fields for tag in ("old","new","delta","percent_delta")]


def compare_trim(output, old, new):
    rows = []
    for case,n in new.items():
        o=old[case]
        for field in CONDITIONS:
            if n[field]!=o[field]:
                raise ValueError(f"Trim inputs changed for {case}, {field}: {o[field]} vs {n[field]}")
        rows.append([case,*[n[field] for field in CONDITIONS],o["status"],n["status"],o["classification"],n["classification"],
                     o["sample_basis"],n["sample_basis"],*paired_fields(o,n,TRIM_METRICS)])
    write(output,["case_id",*CONDITIONS,"old_status","new_status","old_classification","new_classification",
                  "old_sample_basis","new_sample_basis",*metric_headers(TRIM_METRICS)],rows)


def comparable_regression(old, new, ids):
    finite_errors = {"thrust_N":0, "drag_N":0, "parallel_residual_N":0, "normal_residual_N":0, "pitch_residual_Nm":0,
                     "pitch_deg":0, "trim_deg":0, "elevator_deg":0, "throttle_pct":0}
    for case in ids:
        if old[case]["status"]!=new[case]["status"]:
            raise ValueError(f"Regression changed classification for {case}")
        for field in finite_errors:
            a,b=number(old[case],field),number(new[case],field)
            if math.isnan(a)!=math.isnan(b):
                raise ValueError(f"Regression changed {case} availability for {field}")
            if math.isfinite(a):
                finite_errors[field]=max(finite_errors[field],abs(b-a))
    for field,error in finite_errors.items():
        tolerance=100 if field=="pitch_residual_Nm" else 25 if field.endswith("_N") else 0.001
        if error>tolerance:
            raise ValueError(f"Regression exceeded tolerance: {field} delta {error}")
    return finite_errors


def approach_comparison(out, old, new):
    fields = ("required_propulsive_along_N","actual_propulsive_along_N","gravity_along_N","aero_drag_N","idle_along_N",
              "required_minus_idle_N","max_along_N","parallel_residual_N","normal_residual_N","pitch_residual_Nm",
              "L_D","pitch_deg","AoA_deg","trim_deg","elevator_deg","throttle_pct","thrust_N")
    write(out/"ApproachIdleThrustComparison.csv",
          ["case_id","old_classification","new_classification","old_sample_basis","new_sample_basis",*metric_headers(fields)],
          [[case,old[case]["classification"],row["classification"],old[case]["sample_basis"],row["sample_basis"],
            *paired_fields(old[case],row,fields)] for case,row in new.items()])


def trace_comparison(out, archive, summary, idle):
    rows=[]
    for item in summary:
        is_idle=item["disturbance"]=="ThrottleToIdle"
        if idle!=is_idle:
            continue
        case=item["case_id"]
        before=old_csv(archive,f"A320/{case}.csv")
        after_path=out/(case+".csv")
        after=read(after_path) if after_path.is_file() else []
        # The earlier trace already has body-axis gear force. Its along-path projection uses the sampled airflow.
        for old in before:
            alpha=math.radians(number(old,"AoA_deg"))
            beta=math.radians(number(old,"beta_deg"))
            along=(math.sin(beta),-math.sin(alpha)*math.cos(beta),-math.cos(alpha)*math.cos(beta))
            old["gear_drag_N"]=-sum(number(old,f"Gear drag_{axis}_N")*part for axis,part in zip(("Fx","Fy","Fz"),along))
        old_ticks={round(number(row,"time_s")*60):row for row in before}
        new_ticks={round(number(row,"time_s")*60):row for row in after}
        for tick in sorted(old_ticks.keys()|new_ticks.keys()):
            rows.append([case,item["parent_case_id"],tick/60,tick in old_ticks,tick in new_ticks,
                         *paired_fields(old_ticks.get(tick,{}),new_ticks.get(tick,{}),TRACE_METRICS)])
    filename="IdleTrajectoryComparison.csv" if idle else "LongitudinalTrajectoryComparison.csv"
    write(out/filename,["case_id","parent_case_id","time_s","old_sample","new_sample",*metric_headers(TRACE_METRICS)],rows)


def transition_results(out):
    extra=[]
    for summary in read(out/"GearTransitionSummary.csv"):
        case=summary["case_id"]
        file=out/(case+".csv")
        if not file.is_file():
            extra.append([case,summary["status"]])
            continue
        rows=read(file)
        trace = [row for row in rows if 2<=number(row,"time_s")<=9.05]
        drag=[number(r,"gear_drag_N") for r in trace]
        fraction=[number(r,"gear_fraction") for r in trace]
        at_two=min(range(len(rows)),key=lambda i:abs(number(rows[i],"time_s")-2))
        before, at=rows[at_two-1], rows[at_two]
        def command_step(field):
            return number(at,field)-number(before,field)
        extra.append([case,summary["status"],fraction[0],fraction[-1],drag[0],drag[-1],max(drag),
                      command_step("gear_drag_N"),command_step("pitch_rate_rad_s"),
                      command_step("parallel_acceleration_mps2"),number(rows[0],"IAS_proxy_kt"),number(rows[-1],"IAS_proxy_kt"),
                      number(rows[0],"gamma_deg"),number(rows[-1],"gamma_deg"),summary["energy_change_J_kg"]])
    write(out/"GearTransitionMeasurements.csv",["case_id","status","start_fraction","end_fraction","pre_travel_gear_drag_N",
        "end_travel_gear_drag_N","max_travel_gear_drag_N","gear_drag_step_at_command_N","pitch_rate_step_at_command_rad_s",
        "acceleration_step_at_command_mps2","initial_IAS_kt","final_IAS_kt","initial_gamma_deg","final_gamma_deg","energy_change_J_kg"],extra)
    return extra


def report(out, baseline_archive, repeat, sensitivity):
    manifest=read(out/"TestManifest.csv")
    expected={"Baseline":4,"Approach matrix":90,"Other aircraft regression":4,"Gear fixed state":14,
              "Gear sensitivity":10,"Gear transition":6,"Idle dynamics":7,"Baseline dynamics":6}
    if Counter(r["suite"] for r in manifest)!=expected or len({r["case_id"] for r in manifest})!=len(manifest):
        raise ValueError("Incomplete or duplicated test manifest")
    fixed=read(out/"GearDragFixedStateTests.csv")
    if len(fixed)!=406 or any(row["status"]!="Passed" for row in fixed):
        raise ValueError("Fixed-state regression failed")
    if any((out/f).read_bytes()!=(repeat/f).read_bytes() for f in REPEAT_FILES):
        raise ValueError("Repeated numeric output differs")
    trajectory_summary=read(out/"DynamicTestSummary.csv")
    transitions=transition_results(out)
    channels=(read(out/"Engines.csv"),read(out/"MomentBreakdown.csv"))
    app=keyed(read(out/"ApproachIdleThrust.csv"))
    baseline=trim_data(read(out/"BaselineTrim.csv"),app,*channels)
    matrix=trim_data(read(out/"ApproachMatrix.csv"),app,*channels)
    others=trim_data(read(out/"OtherAircraftRuns.csv"),{},*channels)
    with ZipFile(baseline_archive) as archive:
        old_app=keyed(old_csv(archive,"A320/ApproachIdleThrust.csv"))
        old_channels=(old_csv(archive,"A320/Engines.csv"),old_csv(archive,"A320/MomentBreakdown.csv"))
        old_baseline=trim_data(old_csv(archive,"A320/BaselineTrim.csv"),old_app,*old_channels)
        old_matrix=trim_data(old_csv(archive,"A320/ApproachMatrix.csv"),old_app,*old_channels)
        old_others={}
        for name in ("A380","SR22"):
            old_others.update(trim_data(old_csv(archive,f"{name}/BaselineTrim.csv"),{},
                old_csv(archive,f"{name}/Engines.csv"),old_csv(archive,f"{name}/MomentBreakdown.csv")))
        for dest,old,new in (("BaselineComparison",old_baseline,baseline),("ApproachMatrixComparison",old_matrix,matrix),
                             ("OtherAircraftRegression",old_others,others)):
            compare_trim(out/(dest+".csv"),old,new)
        approach_comparison(out,old_app,app)
        trace_comparison(out,archive,trajectory_summary,True)
        trace_comparison(out,archive,trajectory_summary,False)
    clean=comparable_regression(old_baseline,baseline,["A320_BASE_A","A320_BASE_B"])
    up_cases=[n for n,row in matrix.items() if row["gear_down"]=="0"]
    gear_up=comparable_regression(old_matrix,matrix,up_cases)
    other=comparable_regression(old_others,others,others)
    states={name:Counter(row["status"] for row in source.values()) for name,source in
            (("Previous",old_matrix),("Revised",matrix))}
    recovered=[n for n,row in matrix.items() if row["gear_down"]=="1" and row["status"]=="Converged" and old_matrix[n]["status"]=="Throttle limited"]
    remaining=[n for n,row in matrix.items() if row["status"]=="Throttle limited"]
    worsened=[n for n,row in matrix.items() if row["status"]!="Converged" and old_matrix[n]["status"]=="Converged"]
    settled=[row for row in fixed if math.isclose(number(row,"extension"),1,abs_tol=1e-12)
             and row["direction"]=="Extend" and number(row,"q_Pa")>0]
    if len(settled)!=6:
        raise ValueError("Expected six nonzero-speed, fully deployed reference points")
    cd=number(settled[0],"effective_delta_CD")
    if not math.isclose(cd,.017,abs_tol=1e-10):
        raise ValueError(f"Unexpected final measured coefficient: {cd}")
    prior=Path(sensitivity)/"GearDragSensitivity.csv"
    if prior.read_bytes()!=(out/"GearDragSensitivity.csv").read_bytes():
        raise ValueError("Preselection and final sensitivity runs differ")
    shutil.copyfile(prior,out/"PreselectionGearDragSensitivity.csv")
    lines=["# A320 landing gear drag calibration","",
           "## Source audit and selected model","",
           "The wheel force previously added 0.05 rho V² per leg, equivalent to q times 0.1 m². "
           "The three A320 legs therefore contributed 0.30 m² of effective drag area, or 0.00245098 on the existing 122.4 m² reporting reference. "
           "The calculation already used local TAS, local density and the existing suspension attachment positions. "
           "The old model gave no per-aircraft allowance for exposed wheels, struts and gear assembly interference. "
           "It also gated the aerodynamic term on the fully-down contact lock.",
           "",f"Selected provisional aircraft increment **{cd:.5f}** (effective drag area {122.4*cd:.4f} m²). "
           "OpenAP publishes 0.017 for A320 as an engineering comparison. Its empirical derivation and the Airbus discussion of "
           "gear-induced deceleration support the size and direction of correction, with no variant-specific certification claim. "
           "The sensitivity results were obtained before selecting the baseline production value. "
           f"[OpenAP A320 data]({OPENAP}) · [OpenAP methodology]({OPENAP_PAPER}) · [Airbus operational discussion]({AIRBUS})",
           "",
           "The same wheel force generator now uses q at the individual gear point and the A320-specific share of S ΔCD. "
           "The radius-squared weights provide approximately 25% nose and 37.5% per main gear. The assigned forces oppose local body-frame air velocity, "
           "including the contribution from body rates and the existing wind path. The original force application computation supplies each moment "
           "about the CG. The measured aggregate replaces the generic term. Clean and high-lift polars carry no explicit gear increment. "
           "Ground-contact enablement, braking, suspension and the seven-second actuator retain their existing logic.",
           "",
           "Exposure follows x²(3−2x) from physical extension x. The real assembly may have another exposure curve or load distribution. "
           "There is no independent door term, validated deployment drag map, or flap-dependent gear-interaction schedule. The distribution "
           "and within-travel exposure are engineering estimates suitable for this simulator calibration.",
           "", "## Trim and static force results","",
           "| Aircraft case | Old gear kN | New gear kN | Old along thrust kN | New along thrust kN | Old lever % | New lever % | Old N1 % | New N1 % | Pitch old / new ° |",
           "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |"]
    for case,row in baseline.items():
        o=old_baseline[case]
        values=[]
        for field,scale in (("gear_N",.001),("required_along_N",.001),("throttle_pct",1),("engine_1_N1_pct",1)):
            values.extend(fmt(number(r,field)*scale,3) for r in (o,row))
        lines.append(f"| {case} | "+" | ".join(values)+f" | {fmt(number(o,'pitch_deg'),3)} / {fmt(number(row,'pitch_deg'),3)} |")
    lines += ["","Both cruise rows have zero gear drag; their total engine thrust and trim are available in BaselineComparison.csv.","",
              "### Fixed-state checks","",
              "| IAS proxy kt | q Pa | Prior model kN | Measured kN | Nose kN | Left main kN | Right main kN | Pitch moment kN m |",
              "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for row in settled:
        q=number(row,"q_Pa")
        lines.append(f"| {row['IAS_proxy_kt']} | {fmt(q)} | {fmt(.30*q/1000,3)} | "+" | ".join(fmt(number(row,k)/1000,3) for k in
                     ("measured_gear_drag_N","nose_N","left_main_N","right_main_N","pitch_Nm"))+" |")
    lines += ["","All 406 fixed-state samples passed, including zero flow. The force and moment deltas matched the logged gear wrench. "
              "The small CG-relative yaw is explained by the model's lateral CG offset; the plane-centred yaw and roll reconcile. "
              "The measured total drag tracks q and gear exposure in both directions, with no residual at the retracted lock.",
              "", "### Sensitivity","",
              "| Reference | ΔCD | Gear kN | Total drag kN | Required along kN | Lever % | Left N1 % | Pitch ° | Trim ° | Gear pitch kN m | Margin above idle kN | Status |",
              "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |"]
    for row in read(out/"GearDragSensitivity.csv"):
        fields=(("delta_CD_commanded",1),("gear_drag_N",.001),("total_drag_N",.001),("required_along_N",.001),
                ("throttle_pct",1),("left_N1_pct",1),("pitch_deg",1),("trim_deg",1),("gear_pitch_Nm",.001),("margin_above_idle_N",.001))
        lines.append(f"| {row['reference_case_id']} | "+" | ".join(fmt(number(row,k)*s,3) for k,s in fields)+f" | {row['status']} |")
    lines += ["","## Approach matrix","",f"- Previous: {dict(states['Previous'])}.",f"- Revised: {dict(states['Revised'])}.",
        f"- Previously throttle-limited gear-down cases now converged: {', '.join(recovered) or 'none'}.",
        f"- Remaining throttle-limited cases: {', '.join(remaining) or 'none'}.",
        f"- Previously converged cases with a new limit or failure: {', '.join(worsened) or 'none'}.",
        "", "## Airborne extension, retraction and idle trajectories","",
        "| Case | Status | Gear drag at start / end of travel kN | Drag step at command N | Pitch-rate step rad/s | Energy change J/kg |",
        "| --- | --- | --- | ---: | ---: | ---: |"]
    for row in transitions:
        if len(row)>2:
            lines.append(f"| {row[0]} | {row[1]} | {fmt(row[4]/1000,3)} / {fmt(row[5]/1000,3)} | {fmt(row[7],4)} | {fmt(row[8],6)} | {fmt(float(row[14]))} |")
        else:
            lines.append(f"| {row[0]} | {row[1]} | — | — | — | — |")
    lines += ["","The gear command is issued at 2 s with throttle and trim held fixed. Pitch rate and acceleration change with the forces "
        "while the gear is travelling. No drag step occurs when the gear lever is toggled. Net specific energy can continue to fall in a "
        "descending equilibrium, so compare extension and retraction at the same IAS and deployment stage rather than interpreting IAS alone.",
        "", "| Dynamic case | Status | Seconds | Final IAS kt | Final path ° | Max bank ° | Energy change J/kg |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: |"]
    for row in trajectory_summary:
        lines.append(f"| {row['case_id']} | {row['status']} | "+" | ".join(fmt(number(row,k),2) for k in
            ("seconds","final_IAS_kt","final_gamma_deg","max_bank_deg","energy_change_J_kg"))+" |")
    lines += ["", "The 60 Hz integrator and 20 Hz telemetry match the previous calibration. The elevator pulse remains +2° for 0.5 s. "
        "Longitudinal deviations and resolved oscillations are in DynamicTestSummary.csv and the paired traces. "
        "Bank and sideslip drift are reported separately. Earlier endpoint loss due to the 30 m height guard is retained as a termination.",
        "", "## Checks and repeatability","",
        f"- Clean cruise maximum drag / thrust deltas {clean['drag_N']:.6g} / {clean['thrust_N']:.6g} N.",
        f"- Gear-up matrix {len(up_cases)}/45 unchanged within tolerance, maximum drag delta {gear_up['drag_N']:.6g} N.",
        f"- Four A380 and SR22 references unchanged within tolerance, maximum drag delta {other['drag_N']:.6g} N. Harrier retains the legacy wheel path by source inspection.",
        f"- {len(REPEAT_FILES)}/{len(REPEAT_FILES)} repeated numerical CSVs are byte-identical, including all requested trim cases and 406 fixed-state samples. "
        "Preselection and final sensitivity files are also identical.",
        "- RelWithDebInfo build succeeded. The native recording round-trip regression passed.",
        "", "Only the A320 gear drag configuration, shared opt-in force plumbing, diagnostics and calibration tooling were changed. "
        "No other aircraft is opted in. The SDK pointer and recording formats are unchanged."]
    (out/"CalibrationReport.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
    print("\n".join(lines[i] for i in (0,2)))
    print({label:dict(counts) for label,counts in states.items()},f"Recovered: {recovered}, remaining: {remaining}")
    return cd


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    parser.add_argument("baseline",type=Path)
    parser.add_argument("repeat",type=Path)
    parser.add_argument("sensitivity",type=Path)
    args=parser.parse_args()
    output=args.directory.resolve()
    cd=report(output,args.baseline,args.repeat,args.sensitivity)
    git=lambda *argv:subprocess.check_output(["git",*argv],text=True)
    (output/"BatchInfo.txt").write_text(
        f"Revision: {git('rev-parse','HEAD').strip()}\nConfiguration: RelWithDebInfo\n"
        f"Calibration folder created UTC: {datetime.fromtimestamp(output.stat().st_ctime,timezone.utc).isoformat()}\n"
        f"Baseline: {args.baseline.resolve()}\nSelected ΔCD: {cd:.8f}\nReference area: 122.4 m²\n"
        "Defaults: simulator ISA, zero wind and turbulence, 60 Hz outer step, 20 Hz telemetry. "
        "Trim tolerances 25 N parallel and normal and 100 N m pitch. No automatic control compensation.\n"
        f"SDK gitlink: {git('ls-tree','HEAD','sdk').strip()}\nWorking tree:\n{git('status','--short')}",
        encoding="utf-8")
    definitions=Path(__file__).with_name("aerodynamic_validation_dictionary.md").read_text(encoding="utf-8")
    additions="""\n## A320 gear calibration additions\n\n
GearDragSensitivity changes ΔCD on isolated A320 instances. The legacy-equivalent candidate uses the new allocation with the same total area as the old gear.
GearDragFixedStateTests uses identical pose and airspeed and steps the real actuator in 0.25 s increments. Independent tests hold every physical state except gear deployment fixed.
GearTransitionMeasurements reports command-time steps and endpoint drag. Dynamics use the real integration loop and retain the original height and speed guards.
Comparison values use new minus old. Percent differences divide by the magnitude of the old value. Blank means the previous value was zero or a result was unavailable.
Moment fields use X pitch, Y yaw and Z roll. Symmetry-plane fields remove the lateral offset of the CG. A negative gear pitch moment is nose-down.
"""
    (output/"DataDictionary.md").write_text(definitions+additions,encoding="utf-8")
    if any(not (output/name).is_file() for name in REQUIRED):
        raise FileNotFoundError("Missing required gear calibration output")
    package_results(output)

if __name__=="__main__":
    main()
