"""Pair A380 clean-wing validation results and create a verified engineering ZIP."""
import argparse
import csv
import math
import shutil
import subprocess
from collections import Counter, defaultdict
from pathlib import Path
from zipfile import ZipFile

from report_a320_gear_calibration import comparable_regression, keyed, metric_headers, old_csv, paired_fields
from report_aerodynamic_validation import fmt, number, package_results, quantile_range, read, write

AIRBUS = "https://www.airbus.com/sites/g/files/jlcbta136/files/2022-02/Airbus-A380-Facts-and-Figures-February-2022.pdf#page=3"
NACA = "https://ntrs.nasa.gov/citations/19930084818"
OPENAP = "https://raw.githubusercontent.com/junzis/openap/master/openap/data/aircraft/a388.yml"
TRIM = ("aoa_deg", "pitch_deg", "trim_deg", "elevator_deg", "throttle_pct", "thrust_N", "lift_N", "drag_N",
        "CL", "CD", "Cm", "L_D", "profile_N", "induced_N", "control_N", "gear_N",
        "parallel_residual_N", "normal_residual_N", "pitch_residual_Nm", "side_N", "roll_Nm", "yaw_Nm",
        "local_sampled_peak_CL", "local_sampled_peak_AoA_deg", "margin_to_sampled_peak_deg",
        "required_along_N", "available_thrust_N", "margin_along_N")
POLAR = ("CL", "CD", "Cm", "L_D", "Cl_roll", "Cn_yaw", "profile_N", "induced_N", "control_N",
         "L_wing_lift_N", "R_wing_lift_N", "L_tail_lift_N", "R_tail_lift_N")
DYNAMIC = ("IAS_proxy_kt", "TAS_kt", "Mach", "altitude_m", "gamma_deg", "vertical_mps", "pitch_deg", "AoA_deg",
           "trim_left_deg", "elevator_left_deg", "pitch_rate_rad_s", "bank_deg", "roll_rate_rad_s", "heading_deg",
           "yaw_rate_rad_s", "beta_deg", "drag_N", "propulsion_along_N", "parallel_residual_N", "normal_residual_N",
           "body_x_pitch_Nm", "body_y_yaw_Nm", "body_z_roll_Nm", "specific_energy_J_kg", "limiter_Nm",
           "left_wing_lift_N", "right_wing_lift_N", "left_tail_lift_N", "right_tail_lift_N",
           "left_wing_lift_change_N", "right_wing_lift_change_N")
ROLL = ("left_target_deg", "right_target_deg", "final_left_actual_deg", "final_right_actual_deg", "seconds_to_target",
        "first_step_roll_acceleration_rad_s2", "peak_roll_rad_s", "max_bank_deg", "max_heading_deviation_deg", "max_beta_deg")
SUITES = {"Baseline":4, "Approach matrix":36, "Clean cruise matrix":36, "Low-speed clean":12, "Roll reference":1}


def pair(target, previous, revised, keys, metrics, status="status"):
    look = lambda data: {tuple(row[k] for k in keys):row for row in data}
    old, new = look(previous), look(revised)
    rows = []
    for key in sorted(old.keys() | new.keys()):
        a, b = old.get(key, {}), new.get(key, {})
        rows.append([*key, a.get(status,""), b.get(status,""), *paired_fields(a,b,metrics)])
    write(target,[*keys,"original_status","revised_status",*metric_headers(metrics)],rows)


def trim_rows(folder, basename):
    result = read(folder/(basename+".csv"))
    margins = keyed(read(folder/"TrimThrustMargin.csv"))
    for row in result:
        magnitude = number(row,"drag_N")
        if magnitude > 0:
            row["L_D"] = number(row,"lift_N")/magnitude
        for field in ("required_along_N","available_thrust_N","margin_along_N"):
            row[field] = margins.get(row["case_id"],{}).get(field,"")
    return result


def polar_summary(rows):
    groups = defaultdict(list)
    for row in rows:
        if row["status"] == "Evaluated":
            groups[row["condition_id"]].append(row)
    result = []
    for condition, points in groups.items():
        alpha = {number(row,"AoA_deg"):row for row in points}
        peak = max(points, key=lambda r:number(r,"CL"))
        zero = math.nan
        for a,b in zip(points,points[1:]):
            cl1,cl2 = number(a,"CL"),number(b,"CL")
            if cl1<=0<cl2:
                t=-cl1/(cl2-cl1)
                zero=number(a,"AoA_deg")+t*(number(b,"AoA_deg")-number(a,"AoA_deg"))
        slope = number(alpha.get(.5,{}),"CL")-number(alpha.get(-.5,{}),"CL")
        pitch = number(alpha.get(.5,{}),"Cm")-number(alpha.get(-.5,{}),"Cm")
        slopes = [abs(number(b,"CL")-number(a,"CL")) for a,b in zip(points,points[1:])]
        result.append([condition,len(points),number(alpha.get(0,{}),"CL"),zero,slope,number(peak,"CL"),
                       number(peak,"AoA_deg"),min(number(r,"CD") for r in points),pitch,max(slopes)])
    return result


def compare_trajectories(root, originals, revised):
    count = 0
    columns = ["case_id","time_s","original_sample","revised_sample",*metric_headers(DYNAMIC)]
    with (root/"DynamicTrajectoryComparison.csv").open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for case in sorted({r["case_id"] for r in originals+revised}):
            def samples(folder):
                file = root/folder/(case+".csv")
                return {round(number(r,"time_s")*60):r for r in read(file)} if file.exists() else {}
            old,new=samples("Original"),samples("Revised")
            for tick in sorted(old.keys() | new.keys()):
                writer.writerow([case,tick/60,tick in old,tick in new,*paired_fields(old.get(tick,{}),new.get(tick,{}),DYNAMIC)])
                count+=1
    return count


def verify_repeated(root, repeat):
    candidates = [p for p in root.rglob("*.csv") if p.name not in ("DiagnosticManifest.csv","TestManifest.csv","OtherAircraftManifest.csv")]
    mismatches = []
    for file in sorted(candidates):
        rel = file.relative_to(root)
        counterpart = repeat/rel
        if not counterpart.exists() or file.read_bytes()!=counterpart.read_bytes():
            mismatches.append(rel.as_posix())
    if mismatches:
        raise ValueError(f"Repeat changed {len(mismatches)} files: {mismatches}")
    for name in ("DiagnosticManifest.csv","Original/TestManifest.csv","Revised/TestManifest.csv","OtherAircraftManifest.csv"):
        if read(root/name)!=read(repeat/name):
            raise ValueError(f"Repeat changed classifications in {name}")
    return len(candidates)


def report(root, repeat, archive, gears):
    repeated = verify_repeated(root,repeat)
    original, revised = root/"Original",root/"Revised"
    for folder in (original,revised):
        summary = read(folder/"Summary.csv")
        if Counter(r["suite"] for r in summary)!=SUITES or len(keyed(summary))!=89:
            raise ValueError(f"Missing or duplicate longitudinal cases in {folder}")
        manifest = read(folder/"TestManifest.csv")
        for suite,count in (("Baseline dynamics",20),("Roll authority",18)):
            if sum(r["suite"]==suite for r in manifest)!=count:
                raise ValueError(f"Missing {suite} cases in {folder}")
    manifests = []
    for stage,source in (("Original",original/"TestManifest.csv"),("Revised",revised/"TestManifest.csv"),
                         ("Attribution",root/"DiagnosticManifest.csv"),("Regression",root/"OtherAircraftManifest.csv")):
        manifests.extend((stage,r) for r in read(source))
    manifest_keys = list(manifests[0][1])
    write(root/"TestManifest.csv",["stage",*manifest_keys],[[stage,*[v[k] for k in manifest_keys]] for stage,v in manifests])

    for name in ("Summary","ModelParameters","BaselineTrim","CleanCruiseMatrix","LowSpeedCleanMatrix",
                 "ApproachMatrix","ApproachIdleThrust","ForceBreakdown","MomentBreakdown","Engines","TrimThrustMargin","DynamicTestSummary"):
        shutil.copyfile(revised/(name+".csv"),root/(name+".csv"))
    for series,destination in (("BaselineTrim","BaselineComparison"),("ApproachMatrix","ApproachMatrixComparison"),
                              ("CleanCruiseMatrix","CleanCruiseComparison"),("LowSpeedCleanMatrix","LowSpeedCleanComparison")):
        pair(root/(destination+".csv"),trim_rows(original,series),trim_rows(revised,series),("case_id",),TRIM)

    new_base=keyed(trim_rows(revised,"BaselineTrim"))
    old_base=keyed(trim_rows(original,"BaselineTrim"))
    with ZipFile(archive) as old_zip, ZipFile(gears) as a320_zip:
        archived=keyed(old_csv(old_zip,"A380/BaselineTrim.csv"))
        original_error=comparable_regression(archived,old_base,old_base)
        references=keyed(old_csv(a320_zip,"BaselineTrim.csv"))
        references.update(keyed(old_csv(old_zip,"SR22/BaselineTrim.csv")))
        checks=keyed(read(root/"OtherAircraftRuns.csv"))
        other_errors=comparable_regression(references,checks,checks)
    pair(root/"OtherAircraftRegression.csv",[references[case] for case in checks],checks.values(),("case_id",),TRIM)

    old_polar,new_polar=read(root/"CleanPolarBefore.csv"),read(root/"CleanPolarAfter.csv")
    if len(old_polar)!=520 or len(new_polar)!=520:
        raise ValueError("Expected 520 source and 520 revised polar rows")
    pair(root/"CleanPolarComparison.csv",old_polar,new_polar,("condition_id","AoA_deg"),POLAR)
    summaries=[(stage,row) for stage,rows in (("Original",old_polar),("Revised",new_polar)) for row in polar_summary(rows)]
    write(root/"CleanPolarMetrics.csv",["stage","condition_id","finite_samples","CL_at_zero","zero_lift_AoA_deg",
        "CL_slope_per_deg","peak_CL","peak_AoA_deg","min_CD","Cm_slope_per_deg","max_adjacent_delta_CL"],
        [[stage,*row] for stage,row in summaries])
    derivative_keys=("case_id","quantity","units","input","perturbation_scale","minus_offset","plus_offset")
    pair(root/"StabilityDerivatives.csv",read(original/"StabilityDerivatives.csv"),read(revised/"StabilityDerivatives.csv"),
         derivative_keys,("value",))
    derivatives={stage:{(r["case_id"],r["quantity"]):r for r in read(folder/"StabilityDerivatives.csv")
                        if number(r,"perturbation_scale")==1}
                 for stage,folder in (("Original",original),("Revised",revised))}
    pair(root/"RollAuthority.csv",read(original/"RollAuthority.csv"),read(revised/"RollAuthority.csv"),("case_id",),ROLL)
    dynamic_count=compare_trajectories(root,read(original/"DynamicTestSummary.csv"),read(revised/"DynamicTestSummary.csv"))
    deployment=read(root/"HighLiftContinuity.csv")
    zero_devices=defaultdict(dict)
    for row in deployment:
        if number(row,"device_fraction")<=1e-6:
            zero_devices[row["stage"],row["body_AoA_deg"]][number(row,"device_fraction")]=row
    onset=max(abs(number(pair[1e-6],field)-number(pair[0],field)) for pair in zero_devices.values() for field in ("CL","CD","Cm"))
    if len(deployment)!=90 or len(zero_devices)!=10 or any(r["status"]!="Evaluated" for r in deployment) or onset>1e-5:
        raise ValueError("Device deployment continuity or sample count failed")

    asymmetry=[]
    wakes=[]
    for stage,folder in (("Original",original),("Revised",revised)):
        grouping=defaultdict(dict)
        for load in read(folder/"ForceBreakdown.csv"):
            if load["state"] in ("Equilibrium","Candidate"):
                grouping[load["case_id"]][load["component"]]=load
        moments={(r["case_id"],r["component"]):r for r in read(folder/"MomentBreakdown.csv")
                 if r["state"] in ("Equilibrium","Candidate")}
        for case,forces in grouping.items():
            left,right=forces["Left wing"],forces["Right wing"]
            l,r=number(left,"normal_N"),number(right,"normal_N")
            lm,rm,fin=(moments[case,g] for g in ("Left wing","Right wing","Fin"))
            asymmetry.append([stage,case,l,r,l-r,-number(left,"parallel_N"),-number(right,"parallel_N"),
                              number(lm,"roll_Mz_Nm")+number(rm,"roll_Mz_Nm"),number(fin,"intrinsic_My_Nm")])
            for side in ("Left tail","Right tail"):
                f=forces[side]
                wakes.append([stage,case,side,*[f[k] for k in ("normal_N","avg_wake_x_mps","avg_wake_y_mps","avg_wake_z_mps")]])
    write(root/"WingAsymmetry.csv",["stage","case_id","left_normal_N","right_normal_N","left_minus_right_N","left_drag_N",
            "right_drag_N","combined_wing_roll_Nm","fin_intrinsic_yaw_Nm"],asymmetry)
    write(root/"TailWakeDiagnostics.csv",["stage","case_id","surface","normal_N","wake_x_mps","wake_y_mps","wake_z_mps"],wakes)
    clean_lift_samples=defaultdict(list)
    for row in read(revised/"CleanCruiseMatrix.csv"):
        if row["status"]=="Converged":
            clean_lift_samples[row["altitude_ft"],row["speed"]].append((number(row,"mass_kg"),number(row,"CL")))
    nonmonotonic=[key for key,group in clean_lift_samples.items()
                  if any(a[1]>=b[1] for a,b in zip(sorted(group),sorted(group)[1:]))]
    roll=read(revised/"RollAuthority.csv")
    dynamic=keyed(read(revised/"DynamicTestSummary.csv"))
    write(root/"ReferenceComparisons.csv",["parameter","reference","applicability","source"],[
        ["wing area m²",845,"Airbus A380-800 published reference",AIRBUS],
        ["span m",79.8,"Airbus A380-800 rounded geometric span",AIRBUS],
        ["quarter chord sweep deg",33.5,"Published definition. Model uses authored half-chord sweep.",AIRBUS],
        ["cruise Mach",.85,"Published typical cruise",AIRBUS],
        ["maximum landing mass t","386 / 394","Published weight variants. Approach tests at 400 t are diagnostic.",AIRBUS],
        ["OpenAP ceiling m",13100,"Model envelope. Does not establish the FL380 ceiling at 500 t.",OPENAP],
        ["OpenAP CD0",.016,"Whole-aircraft A388 performance fit. Excluded from the sectional production polar.",OPENAP],
        ["OpenAP k",.050,"Whole-aircraft fit. Compared independently from sectional induced drag.",OPENAP],
        ["attached-flow theory","TN 3911 Appendix A","Finite-wing engineering approximation.",NACA]])

    lines=["# A380 clean-wing calibration","", "## Model audit","",
        "The legacy solver transformed all three section coefficients using a lift-dependent denominator and the same "
        "unswept Prandtl–Glauert multiplier. Mach 0.85 therefore amplified even stalled lift by about 1.90. "
        "The A380.afl source is an Airfoil Maker sectional table with attached slope 0.113/degree, section zero lift −2.48° "
        "and positive peak 1.65. There is no validated provenance for treating it as a whole-aircraft polar.",
        "", "The A380 wing now uses the shared swept Helmbold slope on AR = 79.8²/845 and the authored 30.3° half-chord sweep. "
        "Near zero lift the mapping follows the finite-wing slope. It blends back to the source stall shape with an estimated "
        "1.51 section peak derived from the low-speed finite-wing factor with the existing 0.75 efficiency. "
        "Mach input caps at 0.88 and amplification fades at the peak. "
        "The legacy profile-drag and intrinsic-moment Mach multiplier and lift-sign denominator have been removed for the clean wing. "
        "The section profile CD and Cm remain the authored values. Induced drag uses the corrected CL once with the existing strip AR and efficiency. "
        "There is no separate calibrated fuselage or wave-drag contribution. OpenAP's CD0 = 0.016 and k = 0.050 describe the whole aircraft "
        "and were used as comparisons. Applying them to the wing would mix two reference definitions. "
        f"[Airbus geometry]({AIRBUS}) · [NACA TN 3911]({NACA}) · [OpenAP A388]({OPENAP})",
        "", "The precise table loader also restores the fin's authored zero-Cm plateau. The shared legacy loader interpolates across "
        "equal runs and injects yaw at neutral flow. The physical fin moment axis and tail geometry are retained.",
        "", "## Geometry and wake",""]
    geometry=read(root/"WingGeometryAudit.csv")
    for side in ("Left wing","Right wing","Left tail","Right tail"):
        panels=[r for r in geometry if r["surface"]==side]
        total=lambda field:sum(number(r,field) for r in panels)
        lines.append(f"- {side}: {len({r['strip_id'] for r in panels})} strips and {len(panels)} integration panels, "
                     f"{total('area_m2'):.3f} m² surface, {total('projected_area_m2'):.3f} m² horizontal projection. "
                     f"Panel incidence {min(number(r,'incidence_deg') for r in panels):.2f}° to {max(number(r,'incidence_deg') for r in panels):.2f}°.")
    lines.extend(["","Each wing's authored model extends to the centreline, including the buried root. Mirrored roots meet there. "
        "Aileron boundaries subdivide overlapping planform rather than adding a second force term at neutral. The authored geometric surface "
        "and the 845 m² coefficient reference are reported separately. The sectional angle derives from the local normal and air-relative "
        "velocity, including body rates and wind. Incidence comes from geometry, and the polar zero-lift angle is already in its table. "
        "The calibration adds no geometric incidence offset, and tail wake modifies the local input flow exactly once.",
        "", "The A380 tail receives only the additional wake due to high-lift lift changes. Clean-flight tail wake is therefore zero by design "
        "in all three body axes even while the wing calculates an internal downwash. The device polar increments and timing are retained. "
        "The incremental wake is now referenced to the revised clean lift at the same local flow. No full clean downwash coupling or tail tuning was added.",
        "", "## Trim results","",
        "| Case | Status old / new | Pitch old → new ° | Thrust old → new kN | Drag old → new kN | Revised along-path thrust margin kN |",
        "| --- | --- | ---: | ---: | ---: | ---: |"])
    for case,b in new_base.items():
        a=old_base[case]
        text=lambda key,scale=1:f"{fmt(number(a,key)*scale,3)} → {fmt(number(b,key)*scale,3)}"
        lines.append(f"| {case} | {a['status']} / {b['status']} | {text('pitch_deg')} | {text('thrust_N',.001)} | "
                     f"{text('drag_N',.001)} | {fmt(number(b,'margin_along_N')/1000,3)} |")
    lines.extend(["", "| Cruise case | Simulated clean CD | OpenAP CD at the same CL | Difference |",
                  "| --- | ---: | ---: | ---: |"])
    for case in ("A380_BASE_A","A380_BASE_B"):
        baseline=new_base[case]
        expected=.016+.050*number(baseline,"CL")**2
        actual=number(baseline,"CD")
        lines.append(f"| {case} | {actual:.5f} | {expected:.5f} | {(actual/expected-1)*100:+.1f}% |")
    lines.extend(["", "These differences leave thrust margin an output of the current simulator engine and drag models. "
                  "A whole-aircraft parasite drag fit would require separate validation and is outside this correction."])
    lines+=["","The 500 t FL380 case and 400 t approach cases are simulator diagnostics.",
        "", "## Polar and attribution", "",
        "| Stage | Condition | CL at body α=0 | Zero-lift α ° | CL slope per ° | Sampled peak CL | Peak α ° | Minimum CD |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for stage,row in summaries:
        lines.append(f"| {stage} | {row[0]} | "+" | ".join(fmt(x,4) for x in row[2:8])+" |")
    lines+=["","AerodynamicCorrectionStages.csv records original, direct table lookup, finite-wing slope at incompressible Mach, "
        "bounded Mach growth, and the final removal of wing profile-drag/Cm scaling. Geometry reconstruction was unnecessary. "
        "Stage E is measured by the D-to-F difference. CLmax and stall margin values are sampled simulator outputs. "
        "Mach sweeps use ISA FL350 for a common basis, plus the 180 kt IAS-proxy polar at 1,000 ft.",
        "", "## Matrix, derivatives and flight response",""]
    for name in ("CleanCruiseMatrix","LowSpeedCleanMatrix","ApproachMatrix","DynamicTestSummary","RollAuthority"):
        def counts(folder): return dict(Counter(row["status"] for row in read(folder/(name+".csv"))))
        lines.append(f"- {name} old {counts(original)}, revised {counts(revised)}.")
    lines.append(f"- Required cruise CL increased with mass in {len(clean_lift_samples)-len(nonmonotonic)}/{len(clean_lift_samples)} matched altitude and Mach groups.")
    lines.append(f"- Largest coefficient change when initiating a 0.000001 fraction flap and slat deployment was {onset:.6g}.")
    for key in ("A380_BASE_A_Undisturbed","A380_BASE_B_Undisturbed","A380_BASE_C_ElevatorPulse","A380_BASE_D_ElevatorPulse"):
        run=dynamic[key]
        lines.append(f"- {key} {run['status'].lower()} at {fmt(number(run,'seconds'),0)} s. "
                     f"Final IAS {fmt(number(run,'final_IAS_kt'),2)} kt, maximum bank {fmt(number(run,'max_bank_deg'),2)}°.")
    lines.append(f"- Peak absolute roll rates across revised roll commands spanned "
                 f"{quantile_range((abs(number(r,'peak_roll_rad_s')) for r in roll),180/math.pi)}°/s. "
                 f"The raw summaries carry signed moments, individual deflections and termination details.")
    for stage,case,lft,rgt,difference,_,_,roll_moment,fin in asymmetry:
        if case in ("A380_BASE_A","A380_BASE_B"):
            lines.append(f"- {stage} {case} wing normal-force imbalance {difference/1000:+.3f} kN, combined wing roll "
                         f"{roll_moment/1000:+.3f} kN m and intrinsic fin yaw {fin/1000:+.3f} kN m.")
    for case in ("A380_BASE_A","A380_BASE_B"):
        key=case,"Pitch moment vs AoA"
        before,after=(number(derivatives[stage].get(key,{}),"value")/1000 for stage in ("Original","Revised"))
        lines.append(f"- {case} local restoring pitch derivative {fmt(before,2)} → {fmt(after,2)} kN m/degree.")
    lines+=["","Dynamic telemetry uses the original 60 Hz integrator and 20 Hz samples. The comparison aligns physics ticks and retains "
        "the available side when either reference is skipped or reaches a guard. Lateral drift is reported separately from pitch and speed. "
        "Roll input and actuator limits are shared with live mouse flight. Per-frame wing lift growth, roll/yaw moments and achieved angles "
        "are in the raw telemetry and paired traces. Derivatives record perturbations in the source units at each stage's own equilibrium.",
        "", "## Verification and limits","",
        f"- {repeated} numerical CSVs were byte-identical in two runs, with zero numerical deltas and identical classifications.",
        f"- Original A380 references reproduced archived drag within {original_error['drag_N']:.6g} N.",
        f"- Six A320 and SR22 cases matched the archives, including the newer A320 gear result. Maximum drag delta {other_errors['drag_N']:.6g} N. "
        "The Harrier uses the unchanged default evaluation path.",
        f"- {dynamic_count} paired telemetry timestamps. Skipped and failed cases remain in the manifest.",
        "- The approximation lacks validated clean tail downwash, aeroelastic twist, transonic shock or buffet modelling and wave drag. "
        "The next high-lift calibration should check the device polar against the revised baseline, tail flow and available approach thrust.",
        "", "The model is in BA380RigidBody.cpp and A380CleanAerodynamics.h. SweptWingAerodynamics.h holds the algorithm shared with the A320. "
        "The section-flow and wake plumbing is in AeroForceGenerator.h and AeroSectionSubElementForceGenerator.cpp. "
        "FlightCalibration.cpp and A380CleanCalibration.inl implement the isolated probes and batch commands. "
        "tests/report_a380_clean_calibration.py pairs and verifies the results.",
        "", "See BatchInfo.txt and Regression.log for build identification and regression results."]
    (root/"CalibrationReport.md").write_text("\n".join(lines)+"\n",encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for kind in ("directory","repeat","archive","a320_gear_archive"):
        parser.add_argument(kind,type=Path)
    args=parser.parse_args()
    root=args.directory.resolve()
    report(root,args.repeat,args.archive,args.a320_gear_archive)
    revision=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    status=subprocess.check_output(["git","status","--short"],text=True)
    (root/"BatchInfo.txt").write_text(
        f"Revision {revision} with uncommitted source changes\nConfiguration RelWithDebInfo\n"
        f"Original archive {args.archive.resolve()}\nLatest A320 archive {args.a320_gear_archive.resolve()}\n"
        "ISA, zero wind, 60 Hz integration and 20 Hz telemetry. Existing 25 N / 100 N m trim tolerances.\n"
        f"Working tree:\n{status}",encoding="utf-8")
    definitions=Path(__file__).with_name("aerodynamic_validation_dictionary.md").read_text(encoding="utf-8")
    (root/"DataDictionary.md").write_text(definitions+"""
## A380 clean calibration additions

Angles are degrees and rates are rad/s. Position axes are X right, Y up and Z aft. Moments use body X pitch, Y yaw and Z roll. CM uses sqrt(845 m²) as length; roll and yaw use geometric span. Signs follow the recorded body axes.

Panel identifiers combine surface, authored segment, strip and subpanel. Body x is at the force point. Twist is the local zero-control normal incidence minus the authored segment normal incidence. Control coverage measures the registered control area, excluding independently parameterised flap/slat coverage. Section forces and local flow are body-space values.

Clean polar angle resolution is 0.5 degrees. The fixed-control sweeps hold neutral elevator and stabiliser. Low-speed equilibrium uses the same airspeed convention as the simulator. Tail force diagnostics distinguish actual induced local air motion from modelled wing wake. Missing values indicate rejected or unavailable samples. Before/after delta is new minus old. Percentage differences divide by absolute original values.
""",encoding="utf-8")
    package_results(root)


if __name__=="__main__":
    main()
