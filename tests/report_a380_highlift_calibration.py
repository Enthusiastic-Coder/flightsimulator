"""Verify, compare and archive the A380 high-lift calibration."""
import argparse
import csv
import math
import shutil
import statistics
import subprocess
from collections import Counter, defaultdict
from pathlib import Path
from zipfile import ZipFile

from report_a320_gear_calibration import comparable_regression, keyed, old_csv
from report_a380_clean_calibration import AIRBUS, DYNAMIC, OPENAP, ROLL, TRIM, pair, trim_rows
from report_a380_stage2_calibration import copy_member, triples
from report_aerodynamic_validation import fmt, number, package_results, read, write

NASA = "https://ntrs.nasa.gov/api/citations/19930092003/downloads/19930092003.pdf#page=9"
NASA_FOWLER = "https://ntrs.nasa.gov/api/citations/20150006019/downloads/20150006019.pdf#page=4"
OPENAP_DRAG = "https://github.com/junzis/openap/blob/master/openap/drag.py"
AIRBUS_SYSTEMS = "https://studylib.net/doc/27103287/a380-briefing-for-pilots-part-2"
TCDS = "https://www.easa.europa.eu/sites/default/files/dfu/TCDS_EASA_A_110_A380_Iss_16_0.pdf"
POLAR = ("CL","CD","Cm","L_D","Cl_roll","Cn_yaw","wing_lift_N","wing_profile_N","total_profile_N","induced_N",
         "control_N","parasite_N","wing_intrinsic_pitch_Nm","wing_arm_pitch_Nm","left_tail_lift_N","right_tail_lift_N",
         "left_tail_AoA_deg","right_tail_AoA_deg","left_tail_wake_y_mps","right_tail_wake_y_mps","torque_adjustment_Nm",
         "lift_minus_device_N","flap_lift_N","slat_lift_N","clean_profile_N","flap_profile_N","slat_profile_N",
         "flap_intrinsic_pitch_Nm","slat_intrinsic_pitch_Nm")
TRAJECTORY = (*DYNAMIC,"flap_deg","slat_deg","residual_parasite_N",
              "L_tail_AoA_deg","R_tail_AoA_deg","L_tail_wake_y_mps","R_tail_wake_y_mps",
              "engine1_N1_pct","engine1_N2_pct","engine1_N3_pct","engine1_thrust_N","parallel_acceleration_mps2")
THRUST = ("required_propulsive_along_N","actual_propulsive_along_N","gravity_along_N","aero_drag_N","lift_N","L_D",
          "pitch_deg","AoA_deg","trim_deg","elevator_deg","idle_along_N","max_along_N","required_minus_idle_N",
          "max_margin_N","throttle_pct","thrust_N","idle_thrust_N","max_thrust_N")
ROOT_EXPORTS = ("Summary","BaselineTrim","ApproachMatrix","ApproachIdleThrust","ForceBreakdown","MomentBreakdown","Engines",
                "HighLiftDragBreakdown","TailWakeDiagnostics","ConfigurationTransitionSummary")
EXPECTED = ("CalibrationReport.md","DataDictionary.md","BatchInfo.txt","TestManifest.csv",
            "HighLiftModelParameters.csv","HighLiftConfigurationSchedule.csv","DeviceCoverageAudit.csv",
            "SectionHighLiftCoefficients.csv","HighLiftCorrectionStages.csv","HighLiftPolarBefore.csv",
            "HighLiftPolarAfter.csv","HighLiftPolarComparison.csv","StallSpeedEstimates.csv","PFDEnvelopeComparison.csv",
            "BaselineComparison.csv","ApproachMatrixComparison.csv","ApproachThrustComparison.csv","HighLiftContinuity.csv",
            "StabilityDerivatives.csv","DynamicTestSummary.csv","DynamicTrajectoryComparison.csv","IdleTrajectoryComparison.csv",
            "RollAuthority.csv","CleanCruiseRegression.csv","LowSpeedCleanRegression.csv","OtherAircraftRegression.csv",
            "PerformanceComparison.csv","ReferenceComparisons.csv",*(name+".csv" for name in ROOT_EXPORTS))


def archive_checks(root, repeat, before):
    raw = [p for p in root.rglob("*.csv") if p.name!="PerformanceComparison.csv"]
    mismatch=[p.relative_to(root).as_posix() for p in raw
              if not (repeat/p.relative_to(root)).is_file() or (repeat/p.relative_to(root)).read_bytes()!=p.read_bytes()]
    if mismatch:
        raise ValueError(f"Non-deterministic results: {mismatch}")
    for filename in ("HighLiftPolarBefore.csv","HighLiftPolarBefore_Cruise.csv"):
        shutil.copyfile(before/filename,root/filename)
    clean_old=root/"HighLiftPolarBefore_Cruise.csv"
    clean_new=root/"HighLiftPolarAfter_Cruise.csv"
    if clean_old.read_bytes()!=clean_new.read_bytes():
        raise ValueError("Clean Mach 0.85 force polar changed")
    baseline,final=read(root/"HighLiftPolarBefore.csv"),read(root/"HighLiftPolarAfter.csv")
    if len(baseline)!=876 or len(final)!=876:
        raise ValueError("Incomplete high-lift polar")
    if [r["case_id"] for r in baseline]!=[r["case_id"] for r in final]:
        raise ValueError("The pre-change and final polar conditions differ")
    if [r for r in baseline if r["configuration_index"]=="0"]!=[
            {k:r[k] for k in baseline[0]} for r in final if r["configuration_index"]=="0"]:
        raise ValueError("Clean low-speed force polar changed")
    return sum("Manifest" not in p.name for p in raw),baseline,final


def polar_characteristics(polars,stage):
    groups=defaultdict(list)
    for row in polars:
        if row["status"]=="Evaluated":
            groups[(row["configuration"],row["IAS_proxy_kt"])].append(row)
    results=[]
    for (config,speed),series in groups.items():
        by_alpha={number(r,"body_AoA_deg"):r for r in series}
        peak=max(series,key=lambda r:number(r,"CL"))
        crossing=math.nan
        for left,right in zip(series,series[1:]):
            low,high=number(left,"CL"),number(right,"CL")
            if low<=0<high:
                alpha=number(right,"body_AoA_deg")
                crossing=alpha-(alpha-number(left,"body_AoA_deg"))*high/(high-low)
                break
        results.append((stage,config,speed,len(series),number(by_alpha.get(0,{}),"CL"),crossing,
            number(by_alpha.get(.5,{}),"CL")-number(by_alpha.get(-.5,{}),"CL"),number(peak,"CL"),
            number(peak,"body_AoA_deg"),number(peak,"CD"),number(by_alpha.get(24,{}),"CL"),number(by_alpha.get(24,{}),"CD")))
    return results


def compare_motion(root, original_archive):
    older=root/"Before"
    newer=root/"Revised"
    first,last=(read(p/"HighLiftDynamicTestSummary.csv") for p in (older,newer))
    old_transition,new_transition=(read(p/"ConfigurationTransitionSummary.csv") for p in (older,newer))
    if len(first)!=21 or len(last)!=21 or len(new_transition)!=10 or len(read(newer/"HighLiftRollAuthority.csv"))!=18:
        raise ValueError("Incomplete approach dynamics, roll or transition cases")
    for source in (old_transition,new_transition):
        if len(source)!=10: raise ValueError("Incomplete configuration transition manifest")
    shutil.copyfile(newer/"HighLiftDynamicTestSummary.csv",root/"DynamicTestSummary.csv")
    pair(root/"ConfigurationTransitionComparison.csv",old_transition,new_transition,("case_id",),
         ("seconds","final_IAS_kt","final_gamma_deg","max_bank_deg","energy_change_J_kg"))

    original_root=root/"Historical"/"Original"
    archive_names=set(original_archive.namelist())
    counts={}
    for idle,dest in ((False,"DynamicTrajectoryComparison.csv"),(True,"IdleTrajectoryComparison.csv")):
        series=(first+last) if idle else (first+last+old_transition+new_transition)
        names={r["case_id"] for r in series if r["case_id"].endswith("ThrottleToIdle")==idle}
        counts[dest]=0
        with (root/dest).open("x",encoding="utf-8",newline="") as stream:
            writer=csv.writer(stream)
            writer.writerow(["case_id","time_s","original_sample","stage2_sample","revised_sample",
                             *[p+"_"+f for f in TRAJECTORY for p in ("original","stage2","revised","delta")]])
            for case in sorted(names):
                filename=case+".csv"
                if f"A380/{filename}" in archive_names:
                    copy_member(original_archive,f"A380/{filename}",original_root/filename)
                paths=(original_root/filename,older/filename,newer/filename)
                data=[{round(number(r,"time_s")*60):r for r in read(p)} if p.is_file() else {} for p in paths]
                for tick in sorted(set().union(*(d.keys() for d in data))):
                    a,b,c=(d.get(tick,{}) for d in data)
                    row=[case,tick/60,bool(a),bool(b),bool(c)]
                    for field in TRAJECTORY:
                        x,y,z=(number(r,field) for r in (a,b,c))
                        row.extend(v if math.isfinite(v) else "" for v in (x,y,z,z-y))
                    writer.writerow(row)
                    counts[dest]+=1
    return counts


def verify_and_report(root,repeat,prechange,stage2,original,gear):
    repeated,polar_old,polar_new=archive_checks(root,repeat,prechange)
    older=root/"Before"
    newer=root/"Revised"
    with ZipFile(stage2) as stage2_zip,ZipFile(original) as original_zip,ZipFile(gear) as gear_zip:
        history=root/"Historical"/"Stage2"
        for filename in ("BaselineTrim.csv","ApproachMatrix.csv","CleanCruiseMatrix.csv","LowSpeedCleanMatrix.csv",
                         "ApproachIdleThrust.csv","StabilityDerivatives.csv","CleanPolarStage2.csv"):
            copy_member(stage2_zip,filename,history/filename)
        baseline_original=old_csv(original_zip,"A380/BaselineTrim.csv")
        references=keyed(old_csv(gear_zip,"BaselineTrim.csv"))
        references.update(keyed(old_csv(original_zip,"SR22/BaselineTrim.csv")))
        other=keyed(read(root/"OtherAircraftRuns.csv"))
        other_errors=comparable_regression(references,other,other)
        pair(root/"OtherAircraftRegression.csv",[references[k] for k in other],other.values(),("case_id",),TRIM)
        counts=compare_motion(root,original_zip)
    for name in ROOT_EXPORTS: shutil.copyfile(newer/(name+".csv"),root/(name+".csv"))
    old_baselines=trim_rows(older,"BaselineTrim")
    new_baselines=trim_rows(newer,"BaselineTrim")
    baseline_ref=keyed(read(history/"BaselineTrim.csv"))
    comparable_regression(baseline_ref,keyed(old_baselines),baseline_ref)
    clean_base=comparable_regression(baseline_ref,keyed(new_baselines),("A380_BASE_A","A380_BASE_B"))
    triples(root/"BaselineComparison.csv",baseline_original,old_baselines,new_baselines,("case_id",),TRIM)
    old_approach=trim_rows(older,"ApproachMatrix")
    new_approach=trim_rows(newer,"ApproachMatrix")
    archived_approach=keyed(read(history/"ApproachMatrix.csv"))
    comparable_regression(archived_approach,keyed(old_approach),archived_approach)
    triples(root/"ApproachMatrixComparison.csv",(),old_approach,new_approach,("case_id",),TRIM)
    pair(root/"ApproachThrustComparison.csv",read(older/"ApproachIdleThrust.csv"),read(newer/"ApproachIdleThrust.csv"),("case_id",),THRUST)
    clean_errors=[clean_base]
    for name,outname,count in (("CleanCruiseMatrix","CleanCruiseRegression",36),("LowSpeedCleanMatrix","LowSpeedCleanRegression",12)):
        reference=keyed(read(history/(name+".csv")))
        revised=keyed(read(newer/(name+".csv")))
        if len(revised)!=count: raise ValueError(f"Incomplete clean regression for {name}")
        clean_errors.append(comparable_regression(reference,revised,reference))
        pair(root/(outname+".csv"),reference.values(),revised.values(),("case_id",),TRIM)
    pair(root/"HighLiftPolarComparison.csv",polar_old,polar_new,("case_id",),POLAR)
    derivative_keys=("case_id","quantity","units","input","perturbation_scale","minus_offset","plus_offset")
    pair(root/"StabilityDerivatives.csv",read(older/"HighLiftStabilityDerivatives.csv"),
         read(newer/"HighLiftStabilityDerivatives.csv"),derivative_keys,("value",))
    pair(root/"RollAuthority.csv",read(older/"HighLiftRollAuthority.csv"),read(newer/"HighLiftRollAuthority.csv"),("case_id",),ROLL)

    manifest=[]
    for label,file in (("Stage2",older/"TestManifest.csv"),("Revised",newer/"TestManifest.csv"),
                       ("Diagnostic",root/"DiagnosticManifest.csv")):
        manifest.extend((label,r) for r in read(file))
    for label,polars in (("Stage2BeforeSourceChanges",polar_old),("Revised",polar_new)):
        for row in polars:
            manifest.append((label,{"case_id":row["case_id"],"suite":"Fixed high-lift polar","aircraft":"A380","altitude_ft":"1000",
                           "speed":row["IAS_proxy_kt"],"speed_units":"IAS proxy kt","configuration":row["configuration"],
                           "gear_down":"0","gamma_deg":"0","status":row["status"],"detail":row["detail"]}))
    columns=tuple(manifest[0][1])
    write(root/"TestManifest.csv",["stage",*columns],[[stage,*[row.get(c,"") for c in columns]] for stage,row in manifest])
    goal={"Baseline":4,"Approach matrix":96,"Clean cruise matrix":36,"Low-speed clean":12}
    for folder in (older,newer):
        suites=Counter(row["suite"] for row in read(folder/"Summary.csv"))
        if any(suites[name]!=count for name,count in goal.items()):
            raise ValueError(f"Missing longitudinal tests in {folder}: {suites}")
    transition_rows=read(root/"HighLiftContinuity.csv")
    if len(transition_rows)!=225 or any(r["status"]!="Evaluated" for r in transition_rows):
        raise ValueError("Incomplete actuator continuity results")
    if sum(r["suite"]=="Actuator continuity" and r["status"]=="Completed" for _,r in manifest)!=9:
        raise ValueError("A requested actuator path did not reach its target")
    polar_summary=polar_characteristics(polar_old,"Stage2")+polar_characteristics(polar_new,"Revised")
    write(root/"HighLiftPolarMetrics.csv",["stage","configuration","IAS_proxy_kt","samples","CL_at_zero","zero_lift_AoA_deg",
          "local_slope_at_zero_per_deg","sampled_peak_CL","peak_body_AoA_deg","CD_at_peak","CL_at_24","CD_at_24"],polar_summary)
    write(root/"ReferenceComparisons.csv",["reference","quantity_or_method","application","url"],[
        ["Airbus A380 pilot briefing","Detent angles","Verified simulator schedule; unchanged",AIRBUS_SYSTEMS],
        ["Airbus A380 public geometry","845 m²","Aircraft coefficient reference retained",AIRBUS],
        ["NASA trailing-edge data","Chord fraction and deflection","Geometry-based flap camber estimate",NASA],
        ["NASA Fowler correlation","Effective chord changes","Public engineering context; no A380 wind-tunnel dataset",NASA_FOWLER],
        ["OpenAP slotted flap drag","Lambda 0.9, chord exponent 1.38","Flap-covered wing area times actual flap chord fraction",OPENAP_DRAG],
        ["OpenAP A388 aircraft","Point-mass reference only","No whole-aircraft polar added to any section",OPENAP],
        ["EASA A380 type certificate","A380-841 Trent 970 family","400 t approach cases are simulator diagnostics, above published Airbus 386/394 t landing weights",TCDS]])

    new=keyed(new_baselines); old=keyed(old_baselines)
    perf=read(root/"PerformanceComparison.csv")
    stall=read(root/"PFDEnvelopeComparison.csv")
    delta_vls=max(abs(number(r,"illustrative_VLS_CAS_kt")-number(r,"PFD_VLS_CAS_kt")) for r in stall if r["stage"]=="Revised")
    lines=["# A380 high-lift aerodynamic calibration","",
        "The Stage 2 model integrated mirrored mesh-derived coverage and actual actuator angles, but applied device lift through "
        "the legacy finite-wing/Prandtl–Glauert coefficient path. Profile drag and intrinsic Cm device increments inherited the "
        "same Mach factor. Clean and high-lift wake used different downstream attenuation. The revised model retains the Stage 2 "
        "clean reference, actuator logic and existing panel geometry. The PFD continues to use its separate pre-calibration surrogate.",
        "", "## Model and geometry","",
        "The neutral Tracker LOD0 face-reference bounds show separate inboard and outboard flap groups and three leading-edge groups per side. "
        "Projected cross-chord scans through the inner 60% of each face group give mean flap/section chord ratios 0.211 and 0.247. "
        "The leading-edge ratios are 0.042, 0.066 and 0.095. Segment boundaries use mirrored X and area-weighted trapezoid overlap. "
        "The gap between flap groups is retained. Controlled panels retain their original area; no separate lifting surfaces were added. "
        f"[Airbus pilot briefing]({AIRBUS_SYSTEMS}) · [NASA section data]({NASA})",
        "", "The flap camber estimate uses incompressible finite-wing attached slope, the thin-airfoil hinge effectiveness "
        "(π − θ + sin θ)/π, θ = acos(2 c_f/c − 1), and effective deflection 0.65 sin δ. This is a bounded engineering estimate of device "
        "effectiveness at large deflection and omits explicitly modelled Fowler chord extension. Local clean lift is evaluated on the bounded "
        "Stage 2 curve, while the device increment adds directly to it. Flap deployment advances local stall by up to 2° on fully covered sections. "
        "Slats contribute weaker attached camber proportional to their local chord fraction and delay local stall by up to 6°. "
        "The delayed slat curve contributes at the separation transition and leaves the attached clean branch in place. "
        "The mapped AoA stays monotone, and camber/intrinsic moment increments fade beyond the peak. "
        f"[NASA Fowler-method discussion]({NASA_FOWLER})",
        "", "Flap profile ΔCD follows 0.9(c_f/c)^1.38 (S_f/S) sin²δ, with S_f/S implemented as covered section fraction times c_f/c. "
        "Slat profile drag is a projected-area estimate. Flap intrinsic ΔCm uses the thin-airfoil quarter-chord hinge expression "
        "with the same effective deflection and device coverage. Slat camber uses an estimated +0.15 chord moment arm. "
        "Profile, lift and intrinsic moment increments are independent. The force solver applies induced drag once from final CL. "
        "The same existing downstream gain now attenuates the clean and revised incremental wake; the latter is the difference between "
        "the total and clean wake at identical local airflow. The clean wake gain, 0.00665 residual-drag coefficient and landing gear force are unchanged. "
        f"[OpenAP flap profile correlation]({OPENAP_DRAG})",
        "", "## Configuration and attribution","",
        "The retained flap/slat angles are 0/0, 0/20, 8/20, 17/20, 26/23 and 33/23 degrees. Flap and slat rates remain "
        "3 and 2.5 degrees per second. The staging CSV isolates flap lift, slat lift and stall, profile drag, intrinsic moment and wake. "
        "Stage B audits geometry and retains the Stage 2 model. The segment-specific chord ratios first act in Stage C. "
        "The final two stages use the same production equations. The same airborne lever detent cannot directly command CONF 1 to 1+F; "
        "the manifest retains that unsupported transition. The other nine paths use production actuator rates, including automatic retraction.",
        "", "## Trim and thrust","",
        "| Case | Pitch Stage 2 → revised ° | Stabiliser Stage 2 → revised ° | Total thrust Stage 2 → revised kN | Revised status |",
        "| --- | ---: | ---: | ---: | --- |"]
    ref2=next(r for r in new_approach if r["mass_kg"]=="400000" and r["speed"]=="150" and r["gear_down"]=="1" and r["configuration"]=="CONF 2")
    for key in (ref2["case_id"],"A380_BASE_C","A380_BASE_D"):
        a=keyed(old_approach).get(key,old.get(key))
        b=keyed(new_approach).get(key,new.get(key))
        fields=[f"{fmt(number(a,k)*factor,3)} → {fmt(number(b,k)*factor,3)}"
                for k,factor in (("pitch_deg",1),("trim_deg",1),("thrust_N",.001))]
        lines.append(f"| {b['configuration']} | "+" | ".join(fields)+f" | {b['status']} |")
    thrust=keyed(read(newer/"ApproachIdleThrust.csv"))
    lines.extend(["", "| Configuration | Required along-path kN | Settled idle kN | Margin above idle kN | Gear drag kN |",
                  "| --- | ---: | ---: | ---: | ---: |"])
    for key in (ref2["case_id"],"A380_BASE_C","A380_BASE_D"):
        trim=keyed(new_approach).get(key,new.get(key))
        a=thrust.get(key,{})
        values=[fmt(number(a,k)/1000,2) for k in ("required_propulsive_along_N","idle_along_N","required_minus_idle_N")]
        lines.append(f"| {trim['configuration']} | "+" | ".join(values)+f" | {fmt(number(trim,'gear_N')/1000,2)} |")
    lines+=["", f"Approach matrix Stage 2 {dict(Counter(r['status'] for r in old_approach))}, revised "
        f"{dict(Counter(r['status'] for r in new_approach))}. The 400-tonne cases are diagnostics above the published Airbus "
        "386/394 tonne landing masses. Thrust and idle differences use actual vector projections. The inherited five-leg "
        "A380 gear-drag model still warrants independent calibration; the high-lift change did not absorb that discrepancy.",
        "", "## Polars, stall and flight response","",
        "| Stage | Configuration at 150 kt | CL at zero AoA | Sampled peak CL | Body AoA at peak ° |",
        "| --- | --- | ---: | ---: | ---: |"]
    for row in polar_summary:
        if abs(float(row[2])-150)<.01:
            lines.append(f"| {row[0]} | {row[1]} | {row[4]:.3f} | {row[7]:.3f} | {row[8]:.1f} |")
    lines+=["","One-g stall speeds use neutral-elevator, zero-stabiliser sampled lift at 150 kt, ISA density, no vertical thrust support "
        f"and an illustrative 1.23× CAS reference. The largest revised PFD VLS surrogate discrepancy is {delta_vls:.2f} kt. "
        "These points are not evaluated trimmable stalls or certified stall speeds. High-angle force-only samples report the "
        "pre-limit wrench; the physical integrator retains the torque guard.",
        "", f"The paired logs contain {sum(counts.values())} matched or one-sided timestamps. "
        "Configuration changes hold the original settled throttle, elevator and stabiliser, and run the real actuator and six-DOF integrator. "
        "Idle tests hold trim and ramp down through the existing spool model. Specific energy and IAS are separate signals; "
        "airspeed can rise as the path steepens while mechanical energy falls.", ""]
    for name in ("HighLiftDynamicTestSummary","ConfigurationTransitionSummary","HighLiftRollAuthority"):
        status=lambda path:dict(Counter(r["status"] for r in read(path/(name+".csv"))))
        lines.append(f"- {name} Stage 2 {status(older)}, revised {status(newer)}. Terminations and skipped infeasible references remain in the manifest.")
    limited=[r for r in new_approach if r["status"]!="Converged"]
    for r in limited:
        lines.append(f"- {r['case_id']} at {r['mass_kg']} kg and {r['speed']} kt, {r['configuration']}, "
                     f"gear {'down' if r['gear_down']=='1' else 'up'}: {r['status'].lower()}. {r['detail']}")
    dynamics=read(newer/"HighLiftDynamicTestSummary.csv")
    for configuration,case in (("CONF 3","A380_BASE_C_Undisturbed"),("FULL","A380_BASE_D_Undisturbed")):
        trace=keyed(dynamics)[case]
        lines.append(f"- {configuration} undisturbed ended at {fmt(number(trace,'final_IAS_kt'),2)} kt IAS proxy, "
                     f"with maximum bank {fmt(number(trace,'max_bank_deg'),2)}° and energy change "
                     f"{fmt(number(trace,'energy_change_J_kg'),1)} J/kg. {trace['detail']}")
    prior_derivatives=read(older/"HighLiftStabilityDerivatives.csv")
    new_derivatives=read(newer/"HighLiftStabilityDerivatives.csv")
    for case in ("A380_HL_CONF2_REFERENCE","A380_BASE_C","A380_BASE_D"):
        def pitch_derivative(rows):
            return next((number(r,"value") for r in rows if r["case_id"]==case and r["quantity"]=="Pitch moment vs AoA"
                         and number(r,"perturbation_scale")==1),math.nan)
        lines.append(f"- {case} local pitch moment derivative {fmt(pitch_derivative(prior_derivatives)/1000,2)} → "
                     f"{fmt(pitch_derivative(new_derivatives)/1000,2)} kN m/degree.")
    lines+=["", "## Regression, cost and limitations","",
        f"- All 50 clean trim references, including the two baselines, matched Stage 2. Maximum clean drag delta "
        f"{max(x['drag_N'] for x in clean_errors):.6g} N. The Mach 0.85 fixed-state polar matched byte-for-byte.",
        f"- All six A320/SR22 cases matched the historical references, maximum drag delta {other_errors['drag_N']:.6g} N. "
        "The Harrier retains the shared default force path.",
        f"- Two full revised runs matched {repeated} numerical CSVs byte-for-byte. Maximum numerical difference was zero. "
        "Manifests also matched. Wall-clock performance timings were excluded.",
        "- RelWithDebInfo build and the native recording round-trip passed."]
    for config in (0,4):
        for model in ("Stage2","Revised"):
            values=[r for r in perf if r["model"]==model and number(r,"configuration_index")==config]
            summary=lambda k:statistics.median(number(r,k) for r in values)
            lines.append(f"- {model} configuration index {config} per-sample median of measured means {summary('mean_sample_us'):.2f} µs, "
                        f"p95 {summary('p95_sample_us'):.2f} µs and p99 {summary('p99_sample_us'):.2f} µs. "
                        "The model uses no wake iterations or added force-pass allocations.")
    lines+=["","The A380-specific equations are in A380HighLiftAerodynamics.h and BA380RigidBody.cpp. AeroForceGenerator and its sectional "
         "force step carry the clean wake reference. FlightCalibration and the A380 high-lift probe includes produce the test data. "
         "Further work should calibrate A380 landing gear drag independently, validate the device and stall estimates with better evidence, "
         "and treat residual lateral divergence as a separate task."]
    (root/"CalibrationReport.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
    base=Path(__file__).with_name("aerodynamic_validation_dictionary.md").read_text(encoding="utf-8")
    (root/"DataDictionary.md").write_text(base+"""
## A380 high-lift calibration

Body axes are X right, Y up, Z aft. Positive X moment pitches nose up. Body AoA is distinct from attitude and the flight-path angle. IAS proxy is the existing simulation conversion; CAS in the stall table is the ideal pitot estimate. Moments are newton-metres. Device force increments in the final rig are projected from current sectional forces; the lift-minus-device field retains the current tail response. It differs from a separately solved clean aircraft. The force-only sweeps use neutral elevator and zero stabiliser. Low-speed atmosphere is ISA at 1,000 ft MSL.

Device coverage is chord-area overlap of the actual aerodynamic subpanel with mirrored X extents from LOD0. Chord fractions are engineering estimates from projected mesh cross sections. Undefined historical component or trimmable stall data stay blank. The paired traces use physics tick alignment and only compute differences where both samples are available.
""",encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("directory","repeat","prechange","stage2","original","gear"):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    root=args.directory.resolve()
    verify_and_report(root,args.repeat,args.prechange,args.stage2,args.original,args.gear)
    head=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    sdk=subprocess.check_output(["git","ls-tree","HEAD","sdk"],text=True).strip()
    (root/"BatchInfo.txt").write_text(f"Revision {head} plus working-tree changes\nSDK {sdk}\nRelWithDebInfo\n"
        f"Pre-change polar capture {args.prechange.resolve()}\nStage 2 baseline {args.stage2.resolve()}\n"
        f"Original archive {args.original.resolve()}\nA320 gear archive {args.gear.resolve()}\n"
        "Deterministic ISA, zero wind, 60 Hz integration and 20 Hz telemetry. Timing CSV excluded from repeat hash.",
        encoding="utf-8")
    missing=[filename for filename in EXPECTED if not (root/filename).is_file()]
    if missing: raise ValueError(f"Missing deliverables: {missing}")
    package_results(root)


if __name__=="__main__":
    main()
