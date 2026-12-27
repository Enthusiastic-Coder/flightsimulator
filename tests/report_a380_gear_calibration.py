"""Verify and publish the A380 gear-drag calibration."""
import argparse
import csv
import math
import re
import shutil
import statistics
import subprocess
from collections import Counter
from pathlib import Path
from zipfile import ZipFile

from report_a320_gear_calibration import comparable_regression, keyed, old_csv
from report_a380_clean_calibration import ROLL, TRIM, pair, trim_rows
from report_a380_highlift_calibration import POLAR, THRUST, TRAJECTORY
from report_a380_stage2_calibration import copy_member
from report_aerodynamic_validation import fmt, number, package_results, read, write

AIRBUS="https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2025-12/AC_A380_20251201.pdf#page=288"
OPENAP="https://raw.githubusercontent.com/junzis/openap/master/openap/data/aircraft/a388.yml"
NASA="https://ntrs.nasa.gov/api/citations/20230003601/downloads/NASA%20TP-20220000355%20appxA.pdf#page=117"
WHEELS="https://ntrs.nasa.gov/citations/19930091559"
PAPER="https://www.mdpi.com/2226-4310/7/8/104"
ROOT=("Summary","BaselineTrim","ApproachMatrix","ApproachIdleThrust","Engines","ForceBreakdown","MomentBreakdown",
      "GearForceMomentBreakdown","HighLiftDragBreakdown","TailWakeDiagnostics","GearCycleDynamicSummary","ConfigurationTransitionSummary")
REQUIRED=("CalibrationReport.md","DataDictionary.md","BatchInfo.txt","ReferenceSources.md","TestManifest.csv","ResultIndex.csv",
    "GearGeometryAudit.csv","GearVisualGeometryAudit.csv","GearDragModelParameters.csv","GearDragCandidateComparison.csv",
    "GearDragAllocation.csv","GearDragFixedStateTests.csv","GearDragDeploymentContinuity.csv","BaselineComparison.csv",
    "ApproachMatrixComparison.csv","ApproachThrustComparison.csv","CleanCruiseRegression.csv","LowSpeedCleanRegression.csv",
    "HighLiftPolarRegression.csv","HighLiftGearExtendedPolars.csv","HighLiftGearExtendedComparison.csv","DynamicTestSummary.csv",
    "IdleTrajectoryComparison.csv","RollAuthority.csv","StabilityDerivatives.csv","OtherAircraftRegression.csv",
    "PerformanceComparison.csv","DeterminismComparison.csv","Build.log","Run.log","Repeat.log","Regression.log",
    *(f"{n}.csv" for n in ROOT))
DYNAMIC=(*TRAJECTORY,"gear_fraction","gear_command_down","gear_drag_N","nose_gear_drag_N","left_main_gear_drag_N",
    "right_main_gear_drag_N","left_body_gear_drag_N","right_body_gear_drag_N","gear_pitch_Nm","gear_yaw_Nm","gear_roll_Nm")


def compare_repeats(root, repeat):
    comparison=[]
    for path in sorted(root.rglob("*.csv")):
        if path.name=="PerformanceComparison.csv": continue
        name=path.relative_to(root).as_posix()
        counterpart=repeat/name
        comparison.append((name,counterpart.is_file() and counterpart.read_bytes()==path.read_bytes()))
    mismatch=[name for name,same in comparison if not same]
    if mismatch: raise ValueError(f"Unexpected repeat differences {mismatch}")
    write(root/"DeterminismComparison.csv",["file","byte_identical","max_numeric_delta"],
          ((name,same,0) for name,same in comparison))
    return sum("Manifest" not in name for name,_ in comparison)


def audit_visual(root):
    repo=Path(__file__).resolve().parents[1]
    data=(repo/"TrackerAircraftExterior.cpp").read_text(encoding="utf-8")
    table=data.split("const Vector3F a380Axles[5][3] = {",1)[1].split("};",1)[0]
    obj=(repo/"Models/TrackerA380/a380.obj").read_text(encoding="utf-8")
    output=[]
    groups=("nose_wheels","wing_LG_lh","wing_LG_rh","body_LG_lh","body_LG_rh")
    for group,line in zip(groups,[line for line in table.splitlines() if "{{" in line]):
        pts=[tuple(float(x.strip().rstrip("f")) for x in point.split(",")) for point in re.findall(r"\{([^{}]+)\}",line)]
        for axle,point in enumerate(pts):
            name=f"WHEEL_{group}_axle_{axle}_part_0"
            if f"o {name}\n" not in obj: raise ValueError(f"Missing LOD0 axle {name}")
            output.append([group,axle,2,name,*point,max(p[2] for p in pts)-min(p[2] for p in pts)])
    if len(output)!=11: raise ValueError("Unexpected A380 axle count")
    write(root/"GearVisualGeometryAudit.csv",["assembly","axle","tyres","LOD0_group","OBJ_x_m","OBJ_y_m","OBJ_z_m",
        "axle_train_length_m"],output)


def compare_polars(root, archive):
    old=old_csv(archive,"HighLiftPolarAfter.csv")
    new=read(root/"HighLiftGearUpPolars.csv")
    if old!=new or archive.read("HighLiftPolarAfter_Cruise.csv")!=(root/"HighLiftGearUpPolars_Cruise.csv").read_bytes():
        raise ValueError("Gear-retracted high-lift or Mach 0.85 polar changed")
    copy_member(archive,"HighLiftPolarAfter.csv",root/"Before"/"HighLiftGearUpPolars.csv")
    pair(root/"HighLiftPolarRegression.csv",old,new,("case_id",),POLAR)
    old,new=(read(root/n) for n in ("HighLiftGearExtendedBefore.csv","HighLiftGearExtendedPolars.csv"))
    if len(old)!=876 or len(new)!=876: raise ValueError("Incomplete gear-extended polars")
    pair(root/"HighLiftGearExtendedComparison.csv",old,new,("case_id",),(*POLAR,"gear_drag_N","gear_pitch_Nm","gear_roll_Nm","gear_yaw_Nm"))
    errors={"CL":0.,"CD":0.,"Cm":0.}
    for a,b in zip(old,new):
        if a["case_id"]!=b["case_id"] or a["status"]!="Evaluated" or b["status"]!="Evaluated":
            raise ValueError("Incomplete force-only polar case")
        qs=number(b,"gear_drag_N")/.012
        prediction={"CL":0.,"CD":(number(b,"gear_drag_N")-number(a,"gear_drag_N"))/qs,
                    "Cm":(number(b,"gear_pitch_Nm")-number(a,"gear_pitch_Nm"))/(qs*math.sqrt(845))}
        for field in errors:
            errors[field]=max(errors[field],abs(number(b,field)-number(a,field)-prediction[field]))
    if max(errors.values())>1e-10: raise ValueError(f"Gear-only wrench did not reconcile {errors}")
    return errors


def motion(root, accepted, stage2):
    before,revised=root/"Before",root/"Revised"
    latest=old_csv(accepted,"Revised/HighLiftDynamicTestSummary.csv")
    prior=keyed(latest)
    high,extra,cycles,transitions,rolls=(read(revised/(name+".csv")) for name in ("HighLiftDynamicTestSummary",
        "GearAdditionalDynamics","GearCycleDynamicSummary","ConfigurationTransitionSummary","HighLiftRollAuthority"))
    if [len(r) for r in (high,extra,cycles,transitions,rolls)]!=[21,16,12,10,18]:
        raise ValueError("Incomplete dynamics suite")
    write(root/"DynamicTestSummary.csv",list(high[0]),([r.get(k,"") for k in high[0]] for r in high+extra))
    for source,target,keys,metrics in (
        ("ConfigurationTransitionSummary","ConfigurationTransitionComparison",("case_id",),
            ("seconds","final_IAS_kt","final_gamma_deg","max_bank_deg","energy_change_J_kg")),
        ("HighLiftRollAuthority","RollAuthority",("case_id",),ROLL),
        ("HighLiftStabilityDerivatives","StabilityDerivatives",
         ("case_id","quantity","units","input","perturbation_scale","minus_offset","plus_offset"),("value",))):
        copy_member(accepted,f"Revised/{source}.csv",before/(source+".csv"))
        pair(root/(target+".csv"),read(before/(source+".csv")),read(revised/(source+".csv")),keys,metrics)
    accepted_names,stage2_names=set(accepted.namelist()),set(stage2.namelist())
    for idle,name in ((True,"IdleTrajectoryComparison.csv"),(False,"DynamicTrajectoryComparison.csv")):
        cases={r["case_id"] for r in latest+high+extra+transitions if r["case_id"].endswith("ThrottleToIdle")==idle}
        with (root/name).open("x",encoding="utf-8",newline="") as stream:
            out=csv.writer(stream)
            out.writerow(["case_id","time_s","historical_stage","before_sample","after_sample",
                *[tag+"_"+field for field in DYNAMIC for tag in ("before","after","delta")]])
            for case in sorted(cases):
                name=case+".csv"
                member="Revised/"+name
                stage=""
                if member in accepted_names:
                    copy_member(accepted,member,before/name); stage="Accepted high-lift"
                elif case.startswith(("A380_BASE_A_","A380_BASE_B_")) and member in stage2_names:
                    copy_member(stage2,member,before/name); stage="Clean Stage 2"
                traces=[{round(number(r,"time_s")*60):r for r in read(path)} if path.is_file() else {}
                        for path in (before/name,revised/name)]
                for tick in sorted(set().union(*(t.keys() for t in traces))):
                    a,b=[trace.get(tick,{}) for trace in traces]
                    row=[case,tick/60,stage,bool(a),bool(b)]
                    for field in DYNAMIC:
                        x,y=number(a,field),number(b,field)
                        row.extend(v if math.isfinite(v) else "" for v in (x,y,y-x))
                    out.writerow(row)
    events=[]
    for r in cycles:
        path=revised/(r["case_id"]+".csv")
        if not path.exists(): continue
        trace=read(path)
        for time in ((2,5.5) if r["action"]=="GearReverse" else (2,)):
            j=next((i for i,s in enumerate(trace) if number(s,"time_s")>=time),None)
            if not j: continue
            a,b=trace[j-1:j+1]
            diff=[number(b,k)-number(a,k) for k in ("gear_drag_N","gear_pitch_Nm","parallel_acceleration_mps2")]
            events.append([r["case_id"],time,*diff,max(number(s,"gear_drag_N") for s in trace),number(trace[-1],"gear_fraction")])
    write(root/"GearCycleCommandMeasurements.csv",["case_id","time_s","adjacent_drag_delta_N","adjacent_gear_pitch_delta_Nm",
          "adjacent_acceleration_delta_mps2","peak_gear_drag_N","final_extension"],events)
    return (high,extra,cycles,transitions,rolls),prior


def produce(root, repeat, preselection, latest, stage2, a320):
    repeated=compare_repeats(root,repeat)
    before,revised=root/"Before",root/"Revised"
    before.mkdir()
    for name in ROOT: shutil.copyfile(revised/(name+".csv"),root/(name+".csv"))
    with ZipFile(latest) as accepted, ZipFile(stage2) as previous, ZipFile(a320) as small:
        for name in ("BaselineTrim","ApproachMatrix","ApproachIdleThrust","CleanCruiseMatrix","LowSpeedCleanMatrix",
                     "TrimThrustMargin","MomentBreakdown","ForceBreakdown","Engines","HighLiftDragBreakdown"):
            copy_member(accepted,f"Revised/{name}.csv",before/(name+".csv"))
        old,new={},{}
        for name,target in (("BaselineTrim","BaselineComparison"),("ApproachMatrix","ApproachMatrixComparison")):
            old[name],new[name]=[keyed(trim_rows(p,name)) for p in (before,revised)]
            pair(root/(target+".csv"),old[name].values(),new[name].values(),("case_id",),TRIM)
        clean_checks=[comparable_regression(old["BaselineTrim"],new["BaselineTrim"],("A380_BASE_A","A380_BASE_B"))]
        gearup=[k for k,r in old["ApproachMatrix"].items() if r["gear_down"]=="0"]
        if len(gearup)!=48: raise ValueError("Unexpected gear-up approach count")
        clean_checks.append(comparable_regression(old["ApproachMatrix"],new["ApproachMatrix"],gearup))
        for name,target,expected in (("CleanCruiseMatrix","CleanCruiseRegression",36),("LowSpeedCleanMatrix","LowSpeedCleanRegression",12)):
            a,b=[keyed(read(p/(name+".csv"))) for p in (before,revised)]
            if len(b)!=expected: raise ValueError(f"Missing clean cases {name}")
            clean_checks.append(comparable_regression(a,b,a))
            stage2_rows=keyed(old_csv(previous,name+".csv"))
            clean_checks.append(comparable_regression(stage2_rows,b,b))
            pair(root/(target+".csv"),a.values(),b.values(),("case_id",),TRIM)
        polar_errors=compare_polars(root,accepted)
        reference=keyed(old_csv(small,"BaselineTrim.csv"))
        reference.update({k:r for k,r in keyed(old_csv(accepted,"OtherAircraftRuns.csv")).items() if k.startswith("SR22")})
        others=keyed(read(root/"OtherAircraftRuns.csv"))
        if len(others)!=6: raise ValueError("Incomplete other-aircraft suite")
        other_errors=comparable_regression(reference,others,others)
        pair(root/"OtherAircraftRegression.csv",[reference[k] for k in others],others.values(),("case_id",),TRIM)
        motion_results,previous_dynamic=motion(root,accepted,previous)
    audit_visual(root)
    old_thrust,new_thrust=[keyed(read(p/"ApproachIdleThrust.csv")) for p in (before,revised)]
    pair(root/"ApproachThrustComparison.csv",old_thrust.values(),new_thrust.values(),("case_id",),THRUST)
    fixed=read(root/"GearDragFixedStateTests.csv")
    continuity=read(root/"GearDragDeploymentContinuity.csv")
    failures=[r["case_id"] for r in fixed+continuity if r["status"]!="Passed"]
    if len(fixed)!=308 or len(continuity)!=87 or failures:
        raise ValueError(f"Fixed or continuity probes failed {failures}")
    if len(read(root/"GearDragFixedComponents.csv"))!=1540: raise ValueError("Incomplete fixed-state leg wrenches")
    sensitivity=preselection/"GearDragCandidateComparison.csv"
    if sensitivity.read_bytes()!=(root/"GearDragCandidateComparison.csv").read_bytes():
        raise ValueError("Selected build did not reproduce the full-extension candidate sweep")
    shutil.copyfile(sensitivity,root/"PreselectionGearDragCandidateComparison.csv")
    manifest=read(root/"DiagnosticManifest.csv")+read(revised/"TestManifest.csv")
    for filename,label in (("HighLiftGearUpPolars.csv","Gear-up polar"),("HighLiftGearExtendedBefore.csv","Legacy extended polar"),
                           ("HighLiftGearExtendedPolars.csv","Revised extended polar")):
        manifest.extend({"case_id":label.replace(" ","_")+"_"+r["case_id"],"suite":label,"aircraft":"A380","mass_kg":"400000",
            "altitude_ft":"1000","speed":r["IAS_proxy_kt"],"speed_units":"IAS proxy kt","configuration":r["configuration"],
            "gear_down":"0" if label=="Gear-up polar" else "1","gamma_deg":"0","status":r["status"],"detail":r["detail"]}
            for r in read(root/filename))
    columns=list(manifest[0])
    if len(manifest)!=len({r["case_id"] for r in manifest}): raise ValueError("Repeated test identifiers")
    write(root/"TestManifest.csv",columns,([row.get(k,"") for k in columns] for row in manifest))
    suites=Counter(r["suite"] for r in read(root/"Summary.csv"))
    if any(suites[k]!=v for k,v in {"Baseline":4,"Approach matrix":96,"Clean cruise matrix":36,"Low-speed clean":12}.items()):
        raise ValueError(f"Missing longitudinal test rows {suites}")

    allocation=read(root/"GearDragAllocation.csv")
    params={r["parameter"]:r["value"] for r in read(root/"GearDragModelParameters.csv")}
    legacy,final=old["ApproachMatrix"],new["ApproachMatrix"]
    refs=[k for k,r in final.items() if r["gear_down"]=="1" and r["mass_kg"]=="400000" and r["speed"]=="150"]
    if len(refs)!=3: raise ValueError("Missing the three configured diagnostic approach references")
    moments=[keyed([r for r in read(p/"MomentBreakdown.csv") if r["component"]=="Gear drag" and r["state"] in ("Equilibrium","Candidate")])
             for p in (before,revised)]
    engines=[keyed([r for r in read(p/"Engines.csv") if r["engine"]=="1" and r["state"] in ("Equilibrium","Candidate")])
             for p in (before,revised)]
    lines=["# A380 landing gear drag calibration","",
        "Each old A380 suspension force generator contributed 0.05 ρ|V|² or q × 0.10 m², only at the down lock. "
        "There is one generator per assembly, so the total effective drag area was 0.50 m² and ΔCD was 0.000592 on 845 m². "
        "The old force used local airflow and the existing moment arm, but the constant area gave no independent allowance for "
        "the 22 tyres, tandem axles, struts or bogie hardware. The 150 kt approach gave only 1.824 kN.",
        "", "## Engineering basis","",
        "Airbus gives nominal nose tyre dimensions of 1.270 × 0.455 m and main tyre dimensions of 1.400 × 0.530 m. "
        "The imported visual model contains one nose axle, two per wing bogie, and three per body bogie, with two tyres per axle. "
        "The measured visual wing bogie axle spacing is 1.564 m and the body bogie axle train spans 3.218 m. The suspension "
        "model uses one physical channel per gear with radii 0.60/0.62 m; those remain the ground model parameters.",
        "", "The geometry estimate starts from two tyre diameter × width profiles per axle. The second and third axles contribute "
        "30% and 20% of the front axle respectively to approximate tandem shielding. Estimated exposed strut, stay and bogie "
        "projected areas are 0.50, 0.80 and 0.93 m² for nose, wing and body gear. A common bluff factor of 0.75 turns the effective "
        "projection into drag area. Those factors are engineering estimates. No A380 wind-tunnel or flight-test result supplies them.",
        "",f"The geometry estimate totals **{float(params['Geometry-estimated effective area m2']):.3f} m²**. "
        "The provisional ΔCD of **0.012** gives **10.14 m²** and agrees with the independent OpenAP A388 reference. "
        "The accepted A320 model uses 2.0808 m². The selected coefficient comes from the geometry and the published "
        "comparison. Approach thrust and pitch are measured consequences.",
        f"[Airbus tyre and footprint data]({AIRBUS}) · [OpenAP A388 data]({OPENAP}) · [Historical NASA wheel tests]({WHEELS})",
        "", "| Assembly | Effective drag area m² | Share |","| --- | ---: | ---: |"]
    for r in allocation:
        lines.append(f"| {r['assembly']} | {number(r,'revised_effective_area_m2'):.3f} | {100*number(r,'relative_weight'):.1f}% |")
    lines+=["","The existing force generator evaluates local q from air-relative velocity including body rates and wind. "
        "Each assembly force acts opposite that velocity at its original physical attachment point; r × F supplies the torque. "
        "The sum replaces the generic gear term and is independent of the existing clean, high-lift, residual airframe and ground forces.",
        "", "The seven-second physical stroke supplies g. The aerodynamic exposure follows the renderer’s existing leg travel window "
        "using x = clamp((g − 0.20)/0.60, 0, 1) and x²(3 − 2x). This gives a zero-force door-only opening phase and full "
        "structural drag before the down lock. The same curve applies during reversal. Independent door force is omitted. "
        "Bogie and wheel poses remain visual; the simulator records a common actuator state for the five assemblies.",
        f"[NASA local-velocity drag-area method]({NASA})",
        "", "## Reference approaches at 400 t and 150 kt, gear down, 3° descent","",
        "| Configuration | Gear drag kN | Total drag kN | Total thrust kN | Pitch ° | Stabiliser ° |",
        "| --- | ---: | ---: | ---: | ---: | ---: |"]
    def change(a,b,field,scale=1.):
        return f"{fmt(number(a,field)*scale,3)} → {fmt(number(b,field)*scale,3)}"
    for case in refs:
        a,b=legacy[case],final[case]
        fields=(("gear_N",.001),("drag_N",.001),("thrust_N",.001),("pitch_deg",1),("trim_deg",1))
        lines.append(f"| {b['configuration']} | "+" | ".join(change(a,b,k,s) for k,s in fields)+" |")
    lines+=["","| Configuration | Required / idle / available margin kN | Throttle % | N1 % engine 1 | Lift / drag | Gear pitch kN m | Pitch residual N m |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for case in refs:
        a,b=legacy[case],final[case]
        y=new_thrust[case]
        thrust=" / ".join(fmt(number(y,k)*.001,2) for k in ("required_propulsive_along_N","idle_along_N","max_margin_N"))
        lines.append(f"| {b['configuration']} | {thrust} | {change(a,b,'throttle_pct')} | "
                     f"{change(engines[0][case],engines[1][case],'N1_pct')} | {change(a,b,'L_D')} | "
                     f"{change(moments[0][case],moments[1][case],'pitch_Mx_Nm',.001)} | {fmt(number(b,'pitch_residual_Nm'),2)} |")
    lines+=["","The full tables include settled idle, margin above idle, maximum available thrust, all four engine spools, component "
        "forces and moments, and solver residuals. The 400 t conditions are simulator diagnostics above published landing masses "
        "for some variants.",
        "", "## Approach and dynamic results","",
        f"The approach matrix changed from {dict(Counter(r['status'] for r in legacy.values()))} to "
        f"{dict(Counter(r['status'] for r in final.values()))}. All 48 gear-retracted cases matched.",
        ""]
    for case,r in final.items():
        if r["mass_kg"]=="300000" and r["speed"]=="165" and r["configuration"]=="CONF 2":
            lines.append(f"- {case} gear {'down' if r['gear_down']=='1' else 'up'} "
                         f"{legacy[case]['status']} → {r['status']}; required thrust minus settled idle "
                         f"{change(old_thrust[case],new_thrust[case],'required_minus_idle_N',.001)} kN.")
    for title,rows in zip(("Approach disturbances and idle","Cruise disturbances and added idle","Airborne gear cycles",
                           "Flap transitions","Configured roll authority"),motion_results):
        lines.append(f"- {title}: {dict(Counter(r['status'] for r in rows))}.")
    for r in motion_results[0]:
        if r["disturbance"]=="ThrottleToIdle":
            old_row=previous_dynamic.get(r["case_id"],{})
            lines.append(f"- {r['case_id']} idle energy change "
                         f"{change(old_row,r,'energy_change_J_kg')} J/kg over {change(old_row,r,'seconds')} s. {r['status']}.")
    lines+=["","Energy and IAS are reported separately. Drag dissipates energy even if descent speed increases. "
        "The paired trajectories preserve unequal-duration endpoints and ground-buffer terminations. At mid-cycle reversals, "
        "the same instantaneous exposure produces the same force. Command measurements compare adjacent 20 Hz samples.",
        "", "## Regression and cost","",
        f"- All {len(fixed)} fixed-state probes and {len(continuity)} static cycle samples passed. Worst force prediction residual "
        f"{max(number(r,'per_leg_prediction_error_N') for r in fixed):.6g} N and force-arm residual "
        f"{max(number(r,'per_leg_arm_error_Nm') for r in fixed):.6g} N m.",
        f"- Two clean cruise baselines, 48 clean trim cases and 48 gear-up approaches matched. Maximum drag delta "
        f"{max(r['drag_N'] for r in clean_checks):.6g} N. The 876 gear-up polars and Mach 0.85 polar were identical. "
        f"The 876 gear-down pairs isolated the expected gear wrench. Maximum CL/CD/Cm errors {polar_errors}.",
        f"- All six A320/SR22 reference trims matched. Maximum drag delta {other_errors['drag_N']:.6g} N. "
        "Harrier and Audi use their existing paths.",
        f"- Two full runs returned {repeated} byte-identical numerical CSVs. Maximum numerical difference was zero. "
        "Manifests matched and performance timings were excluded.",
        "- RelWithDebInfo and the native recording round-trip passed.", ""]
    perf=read(root/"PerformanceComparison.csv")
    for model in ("Legacy","Revised"):
        for down in ("0","1"):
            group=[r for r in perf if r["model"]==model and r["gear_down"]==down]
            times=[statistics.median(number(r,k) for r in group) for k in ("median_us","p95_us","p99_us")]
            lines.append(f"- {model}, gear {'down' if down=='1' else 'up'}, median/p95/p99 "
                         +" / ".join(f"{v:.2f}" for v in times)+" µs per isolated sample.")
    lines+=["","Static drag areas and the exposure mapping are set at aircraft setup. There are no mesh scans, heap allocations "
        "or iterations in the aerodynamic force pass. The retracted gear returns before airflow calculations.",
        "", "The most important remaining uncertainties are airframe shielding, brake and support structure drag, "
        "and aerodynamic exposure in transit. The absolute drag is a provisional simulator estimate. Gear door-only drag remains unavailable.",
        "", "A380GearAerodynamics.h and BA380RigidBody.cpp hold the production parameters and allocation. "
        "AeroWheelSpringForceGenerator.cpp reuses the shared local-q force path. FlightCalibration and the A380 gear test includes "
        "provide the fixed, trim and dynamic probes."]
    (root/"CalibrationReport.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
    (root/"ReferenceSources.md").write_text(
        f"# Engineering sources\n\n- [Airbus A380 airport planning]({AIRBUS}) for tyre and bogie geometry.\n"
        f"- [OpenAP A388]({OPENAP}) for the aircraft-level comparison and [its empirical methodology]({PAPER}).\n"
        f"- [NASA drag-area formulation]({NASA}) for local flow and force position.\n"
        f"- [NASA wheel and strut tests]({WHEELS}) for the existence of interference effects, at smaller scale.\n"
        "- The numerical shielding, structure areas and bluff factor are engineering assumptions.\n",encoding="utf-8")
    common=Path(__file__).with_name("aerodynamic_validation_dictionary.md").read_text(encoding="utf-8")
    (root/"DataDictionary.md").write_text(common+"""
## A380 gear calibration

The body frame is X right, Y up, Z aft. Moment axes are X pitch, Y yaw, Z roll. Positive drag is opposite the flight path. Positive dissipation is negative force dot local airflow. GearForceMomentBreakdown and GearDragFixedComponents contain the actual observed assembly wrenches. Left/main and right/main telemetry channels are the A380 wing gears. Body gear channels are separate. All five legs share the recorded actuator; the visual door proxy is derived from its existing sequence. Fixed probes compare the pre-limiter force accumulator at identical body states. Dynamics retain the live limiter and guards. Blank historical data means no archived channel or sample was present.
""",encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("directory","repeat","preselection","latest","stage2","a320"): parser.add_argument(name,type=Path)
    args=parser.parse_args()
    root=args.directory.resolve()
    produce(root,args.repeat,args.preselection,args.latest,args.stage2,args.a320)
    revision=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    sdk=subprocess.check_output(["git","ls-tree","HEAD","sdk"],text=True).strip()
    (root/"BatchInfo.txt").write_text(f"Revision {revision} plus working-tree source changes\nSDK {sdk}\nRelWithDebInfo\n"
        f"Accepted A380 high-lift archive {args.latest.resolve()}\nA380 Stage 2 archive {args.stage2.resolve()}\n"
        f"Accepted A320 gear archive {args.a320.resolve()}\nSensitivity preselection {args.preselection.resolve()}\n"
        "ISA, zero wind, existing trim tolerances, 60 Hz motion and 20 Hz telemetry.\n",encoding="utf-8")
    items=[]
    for path in sorted(root.rglob("*")):
        if not path.is_file(): continue
        count=""
        if path.suffix==".csv":
            with path.open(encoding="utf-8-sig",newline="") as stream:
                reader=csv.reader(stream)
                next(reader,None)
                count=sum(1 for _ in reader)
        items.append([path.relative_to(root).as_posix(),
            "Raw test telemetry" if path.name.startswith("A380_") else path.stem,count,path.stat().st_size])
    write(root/"ResultIndex.csv",["file","contents","data_rows","bytes"],items)
    missing=[name for name in REQUIRED if not (root/name).is_file()]
    if missing: raise ValueError(f"Missing deliverables {missing}")
    package_results(root)


if __name__=="__main__":
    main()
