"""Build and verify the full and review archives for an executed SR22 Stage 2 batch."""

import argparse
from collections import Counter
import csv
import filecmp
import io
import json
import math
from pathlib import Path
import shutil
import subprocess
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from report_airbus_spoiler_calibration import verified_archive
from report_aerodynamic_validation import number, read, write
from report_sr22_calibration import TIMING, check_determinism, compare, compare_case_tables, flight_modes


def val(row, key):
    try:
        return float(row[key])
    except (KeyError, ValueError, TypeError):
        return math.nan


def f(value, digits=3):
    return f"{value:.{digits}f}" if math.isfinite(value) else "—"


def stable_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return sorted(tuple(row) for row in csv.reader(stream))


def cross_aircraft(out, baseline):
    old = baseline / "AirbusRegression"
    suites = [
        ("A320", baseline / "Before/A320", out / "MultiAircraft/A320"),
        ("A380", baseline / "Before/A380", out / "MultiAircraft/A380"),
        ("Scheduling", old / "FinalScheduling", out / "Scheduling"),
        ("A320-Lateral", old / "A320-Lateral", out / "A320-Lateral"),
        ("A380-Lateral", old / "A380-Lateral", out / "A380-Lateral"),
    ]
    results = []
    for suite, previous, current in suites:
        def inventory(root):
            return {p.relative_to(root): p for p in root.rglob("*.csv") if p.name not in TIMING}
        a, b = inventory(previous), inventory(current)
        for path in sorted(a.keys() | b.keys()):
            if path not in a or path not in b:
                outcome, changes, maximum = "Missing or new", 0, None
            elif filecmp.cmp(a[path], b[path], shallow=False):
                outcome, changes, maximum = "Byte identical", 0, 0
            elif stable_rows(a[path]) == stable_rows(b[path]):
                outcome, changes, maximum = "Identical reordered", 0, 0
            else:
                ref, new = read(a[path]), read(b[path])
                def other_aircraft(row):
                    return not any(str(v).startswith("SR22") for v in row.values())
                ref_filtered = [r for r in ref if other_aircraft(r)]
                new_filtered = [r for r in new if other_aircraft(r)]
                if ref_filtered == new_filtered and (ref_filtered != ref or new_filtered != new):
                    outcome, changes, maximum = "Shared non-SR22 rows identical", 0, 0
                else:
                    outcome, changes, maximum = compare(a[path].read_bytes(), b[path])
            results.append((suite, path.as_posix(), outcome, changes, maximum))
    results.append(("Audi", "", "Static scope check only", "", ""))
    write(out/"OtherAircraftRegression.csv", ("suite","file","status","changed_fields","max_numeric_delta"), results)
    return results


def geometry_audit(out):
    panels = {r["panel"]:r for r in read(out/"Revised/WingPanelGeometry.csv") if r["vertex"]=="0"}
    fields = ("area_m2","projected_area_m2","chord_m","control_area_m2")
    compared = []
    for name, left in sorted(panels.items()):
        if not name.startswith("Left "):
            continue
        right_name = name.replace("Left ","Right ",1)
        right = panels.get(right_name)
        if right is None:
            compared.append((name,right_name,*[""]*10,"Missing mirror"))
            continue
        fields_d = [val(left,k)-val(right,k) for k in fields]
        normal = [val(left,"normal_"+axis)+sign*val(right,"normal_"+axis) for axis,sign in (("x",1),("y",-1),("z",-1))]
        point = [val(left,"force_"+axis+"_m")+sign*val(right,"force_"+axis+"_m") for axis,sign in (("x",1),("y",-1),("z",-1))]
        status = "Matched" if max(abs(x) for x in fields_d+normal+point)<1e-5 else "Authored mirror difference"
        compared.append((name,right_name,*fields_d,*normal,*point,status))
    write(out/"GeometrySymmetryAudit.csv",
          ("left_panel","right_panel","area_error_m2","projected_area_error_m2","chord_error_m","control_area_error_m2",
           "normal_x_mirror_error","normal_y_error","normal_z_error","force_x_mirror_error_m","force_y_error_m","force_z_error_m","status"),
          compared)
    return compared


def derivative_checks(out):
    root=out/"Revised"
    data=read(root/"SR22NormalisedDerivatives.csv")
    indexed={(r["case"],r["condition"],r["variable"],float(r["step"])):r for r in data}
    comparisons=[]
    for key, lower in sorted(indexed.items()):
        if key[3]!=.25:
            continue
        high=indexed.get((*key[:3],.5),{})
        for coefficient in ("CY","Cl","Cn","CL","Cm"):
            a,b=val(lower,coefficient),val(high,coefficient)
            comparisons.append((*key[:3],coefficient,a,b,b-a))
    write(out/"DerivativeStepCheck.csv",("case","condition","perturbation","coefficient","step_0_25","step_0_50","delta"),comparisons)
    poles={(r["case"],r["mode"]):r for r in read(out/"LateralModeAnalysis.csv") if r["condition"]=="Trim power"}
    rates=[]
    telemetry=root/"EquilibriumFollowup/Telemetry"
    for path in sorted(telemetry.glob("*_BalancedRollRate.csv")):
        case=path.stem.removesuffix("_BalancedRollRate")
        samples=read(path)
        t,p=[],[]
        for row in samples:
            time,rate=val(row,"time_s"),abs(val(row,"roll_rate_rad_s"))
            if time<=.10 and rate>1e-8:
                t.append(time)
                p.append(rate)
        fit=math.nan
        if len(t)>2:
            slope=np.polyfit(t,np.log(p),1)[0]
            if slope<0:
                fit=-1/slope
        d=indexed.get((case,"Trim power","Roll rate",.5),{})
        damping=val(d,"dL_Nm")
        speed=val(d,"TAS_mps")
        q=val(d,"q_Pa")
        clp=val(d,"Cl")
        reconstructed=clp*q*(144.9*.09290304)*11.67**2/(2*speed)
        rates.append((case,damping,reconstructed,f(val(poles.get((case,"Roll subsidence"),{}),"time_constant_s"),7),
                      fit,len(t),max((val(r,"limiter_Nm") for r in samples),default=math.nan)))
    write(out/"NonlinearRollComparison.csv",("case","dL_dp_Nm_per_rad_s","reconstructed_dL_dp_Nm_per_rad_s",
          "local_roll_time_constant_s","nonlinear_first_0_1s_fit_s","fit_samples","max_limiter_Nm"),rates)
    return rates


def before_files(out, baseline):
    before=out/"Before"
    before.mkdir(exist_ok=True)
    (before/"SR22").mkdir(exist_ok=True)
    for name in ("CruisePerformanceMatrix","ClimbGlidePerformance","LateralEquilibrium","SR22NormalisedDerivatives",
                 "CorrectionStageComparison","SR22DynamicSummary","PropellerFixedStateTests"):
        shutil.copyfile(baseline/f"Revised/{name}.csv",before/f"{name}.csv")
    for name in ("BaselineTrim","ApproachMatrix","RollAuthority","DynamicTestSummary","AerodynamicSweeps"):
        shutil.copyfile(baseline/f"Revised/SR22/{name}.csv",before/f"SR22/{name}.csv")
    for name in ("EquilibriumTrajectories","EquilibriumInitialisation"):
        shutil.copyfile(baseline/f"Revised/EquilibriumFollowup/{name}.csv",before/f"{name}.csv")
    for name in ("EngineeringReport.md","LateralModeAnalysis.csv","LongitudinalModeAnalysis.csv"):
        shutil.copyfile(baseline/name,before/name)


def manifest(out):
    rows=[]
    revised=out/"Revised"
    for name,case,group in [
        ("TestManifest","case_id","Base validation"),("SolverConsistencyAudit","case","Solver consistency"),
        ("ControlAuthorityComparison","pilot_command_deg","Control authority"),
        ("Stage2FixedControlSweep","case","Fixed-control sweep"),("SR22DynamicSummary","case","Dynamics"),
        ("PropellerFixedStateTests","mode","Propeller"),("SR22ReplayCompatibility","version","Replay"),
        ("ControlSurfaceNeutralReturn","case","Neutral restoration"),
        ("CruiseTrimAndEquilibrium","case","Cruise full equilibrium"),
        ("ApproachTrimAndEquilibrium","case","Approach full equilibrium"),
        ("EquilibriumFollowup/EquilibriumTrajectories","case","Equilibrium trajectories"),
        ("EquilibriumFollowup/RollRateDisturbances","case","Balanced roll disturbance")]:
        for i,r in enumerate(read(revised/f"{name}.csv"), 2):
            status=r.get("status","")
            if group.endswith("full equilibrium"):
                if r["lateral_status"]=="Longitudinal only":
                    continue
                status=r["lateral_status"]
            rows.append((group,r[case],status,r.get("detail",""),f"Revised/{name}.csv",i))
    for path in sorted(revised.glob("*_ControlPulseSummary.csv")):
        for i,r in enumerate(read(path),2):
            rows.append(("Control pulse",r["case"]+" "+r["mode"],r["status"],"",path.relative_to(out).as_posix(),i))
    write(out/"TestManifest.csv",("group","case","status","detail","source","csv_line"),rows)
    return Counter(status for _,_,status,_,_,_ in rows)


def package(out):
    files={p.relative_to(out).as_posix():p for p in out.rglob("*") if p.is_file() and p.name!="ArchiveManifest.json"}
    sizes={name:path.stat().st_size for name,path in sorted(files.items())}
    manifest_path=out/"ArchiveManifest.json"
    manifest_path.write_text(json.dumps(sizes,indent=2)+"\n",encoding="utf-8")
    full=out.with_name(out.name+".zip")
    seven=Path("C:/Program Files/7-Zip/7z.exe")
    listing=out.with_name(out.name+".archive-list.txt")
    listing.write_text("\n".join([*sizes,manifest_path.name])+"\n",encoding="utf-8")
    with out.with_name(out.name+".compression.log").open("w",encoding="utf-8") as log:
        subprocess.run([str(seven),"a","-tzip","-mx=3","-mmt=on",str(full),"@"+str(listing)],
                       cwd=out,stdout=log,stderr=subprocess.STDOUT,check=True)
    verified_archive(full,sizes)
    review=out.with_name(out.name+"_Review.zip")
    included,omitted={},[]
    budget=185_000_000
    with ZipFile(review,"x",ZIP_DEFLATED,compresslevel=4) as zipfile:
        for name,size in sizes.items():
            path=Path(name)
            first=path.parts[0]
            is_raw="Telemetry" in path.parts or (len(path.parts)>2 and path.name.startswith(("A320_","A380_","SR22_")) and path.name.endswith(".csv"))
            raw_sample=(name.startswith("Revised/") and any(ref in path.name for ref in ("BASE_A","BASE_C","BASE_D")) and
                        any(event in path.name for event in ("Equilibrium","BalancedRollRate","Roll_R100","Roll_L100","Elevator_pulse",
                                                             "Manual_trim","Glide","Slow_stall","Flaps_","Windmill","Go_around","Combined")))
            if first=="Repeat" or (is_raw and (not raw_sample or budget<size)) or (size>18_000_000 and not raw_sample):
                omitted.append((name,size,"Duplicate repeat" if first=="Repeat" else "Large raw evidence retained in full archive"))
                continue
            zipfile.write(files[name],name)
            included[name]=size
            if is_raw:
                budget-=size
        stream=io.StringIO()
        writer=csv.writer(stream)
        writer.writerow(("entry","bytes","reason"))
        writer.writerows(omitted)
        omission=stream.getvalue().encode("utf-8")
        zipfile.writestr("ReviewOmissions.csv",omission)
        included["ReviewOmissions.csv"]=len(omission)
        zipfile.writestr("ArchiveManifest.json",json.dumps(included,indent=2)+"\n")
    verified_archive(review,included)
def engineering_report(out, baseline, statuses, deterministic, regressions, geometry, rates):
    rev, prev = out/"Revised", out/"Before"
    cruise=read(rev/"CruisePerformanceMatrix.csv")
    old_cruise=read(prev/"CruisePerformanceMatrix.csv")
    approach=read(rev/"SR22/ApproachMatrix.csv")
    historical=read(rev/"SR22/BaselineTrim.csv")
    failures=read(rev/"PitchTrimAuthority.csv")
    trajectories=read(rev/"EquilibriumFollowup/EquilibriumTrajectories.csv")
    solved=read(rev/"LateralEquilibrium.csv")
    full_rows=[r for r in trajectories if r["mode"]=="Full lateral and longitudinal"]
    moment_rows=[r for r in read(rev/"PropellerMomentBreakdown.csv") if r["group"]=="Non-gravity total"]
    rb={r["case_id"]:r for r in read(prev/"SR22/RollAuthority.csv")}
    ra={r["case_id"]:r for r in read(rev/"SR22/RollAuthority.csv")}
    consistency=Counter(r["status"] for r in read(rev/"SolverConsistencyAudit.csv"))
    dcounts=Counter(x[1] for x in deterministic)
    rcounts=Counter(x[2] for x in regressions)
    def count(rows, wanted):
        return sum(r["status"]==wanted for r in rows)
    this=next(r for r in cruise if list(r.values())[:3]==["1400","3000","160"])
    old=next(r for r in old_cruise if list(r.values())[:3]==["1400","3000","160"])
    brief=f"""# Executive summary

- Cruise convergence improved from {count(old_cruise,"Converged")}/18 to {count(cruise,"Converged")}/18. The 1,400 kg / 3,000 ft / 160 kt TAS case changed from {old['trim_deg']}° at a failed bound to {f(val(this,'trim_deg'))}°.
- Historical trim cases {count(historical,"Converged")}/4. Neutral-pilot approach trim {count(approach,"Converged")}/27. The remaining cases have separate strict pilot-authority probes.
- Verified full-equilibrium launches {count(full_rows,"Completed")}/{len(full_rows)}. The diagnostic reports applied offsets and launch-wrench agreement. The aircraft remains manually controlled.
- Repeat comparison {dict(dcounts)}. Cross-aircraft comparison {dict(rcounts)}. Wall-clock timings are excluded.
"""
    (out/"ExecutiveSummary.md").write_text(brief,encoding="utf-8")
    lines=[brief.replace("# Executive summary","# SR22 Stage 2 engineering report",1),
           "## Longitudinal solver and pitch trim",
           "",
           "The extended cruise batch reused the aircraft after legacy elevator hinge tests. Those tests rotated real panel normals. The external-elevator flag prevented the next deflection from writing the normals, leaving contamination in the force evaluator. Fresh F11 and historical test aircraft never ran that legacy stage. Each calibration stage now owns an independent aircraft, and enabling the external model clears any preceding legacy hinge deflection.",
           "",
           "The consistency probe deliberately applies a different altitude, speed, flap position, throttle and controls on a reused production model before each solve. It compares this with the normal fresh FlightCalibration::run path. Every force sample explicitly sets mass, pose, velocities, gear/flaps and controls and settles the propeller before measuring forces. Identical conditions use the same solver. The glide solver varies path angle at fixed power through the same evaluation.",
           "",
           "Positive pilot and trim commands request nose up. Positive imported elevator hinge angle increases tail lift and pitches nose down. Manual trim remains an equivalent spring-neutral bias at 3°/s and the existing +17°/−10.5° endpoints. The revised continuous linkage keeps the neutral bias and the incremental gain at neutral, while full stick reaches each ± physical travel stop at any trim position. Tail force uses the actual actuator angle once in the plain-flap polar correction. The existing 80°/s actuator, wing incidence, tail geometry, aircraft mass properties and polars were preserved.",
           "",
           "The neutral-pilot search retains 25 N force and 100 N·m pitch tolerances. The auxiliary pilot-authority probe uses 1 N and 1 N·m to distinguish a real solution from a near-stop best effort. Apply Trim explicitly settles the same longitudinal state and leaves all lateral commands at zero. F11 reports lateral equilibrium as a separate diagnostic. The Run All SR22 Tests action uses the same isolated solver suite as the command line.",
           "",
           "| Approach case | Trim bound (°) | Residual pitch (N·m) | Angular stall margin (°) | Pilot diagnostic (°) | Pilot residual (N·m) | Classification |",
           "|---|---:|---:|---:|---:|---:|---|"]
    for r in failures:
        lines.append(f"| {r['case']} | {f(val(r,'trim_only_deg'))} | {f(val(r,'candidate_pitch_residual_Nm'),1)} | {f(val(r,'margin_deg'),2)} | {f(val(r,'full_elevator_pilot_deg'))} | {f(val(r,'full_elevator_pitch_residual_Nm'),2)} | {r['classification']} |")
    lines += ["", "The 75 kt IAS-proxy rows are diagnostic. Exact mass and flap data are in ApproachMatrix.csv. Angular stall margin refers to a sampled fixed-control lift peak. The project combines SR22 reference geometry and a 3,600 lb mass basis, so its precise serial configuration and calibrated airspeed remain uncertain.",
              "", "## Lateral equilibrium and nonlinear flight", "",
              "The old norm divided moments by span and accepted a 15 N-equivalent residual. A roll residual of 153 N·m could meet that test. The SR22 now uses an unscaled six-component norm ≤0.25, which individually bounds each force to 0.25 N and each moment to 0.25 N·m. It searches physical spring-neutral, aileron and rudder bounds and checks the active torque limiter. Airbus policy is unchanged. The integration harness checks actual controls, sideslip and pre-limiter wrench before the first step and holds solved offsets fixed.",
              "", "| Case | Longitudinal-only max bank (°) | Balanced max bank (°) | Balanced duration (s) | Launch force / torque error |",
              "|---|---:|---:|---:|---|"]
    for r in full_rows:
        long=next(x for x in trajectories if x["case"]==r["case"] and x["mode"]=="Longitudinal only")
        lines.append(f"| {r['case']} | {f(val(long,'bank_max_deg'),2)} | {f(val(r,'bank_max_deg'),3)} | {f(val(r,'duration_s'),1)} | {f(val(r,'launch_force_error_N'),5)} N / {f(val(r,'launch_moment_error_Nm'),5)} N·m |")
    lines += ["", "Approach launch clearance is 3,500 ft with the original IAS proxy and slope. TAS is recalculated for that altitude. Undisturbed clean runs use 180 s and approach runs use 60 s. Transient test guards remain enabled. Ground probes still show the accepted suspension limitations.",
              "", "| Roll test | Accepted peak (°/s) | Revised peak (°/s) | Outcome |",
              "|---|---:|---:|---|"]
    for case in ("SR22_BASE_A","SR22_BASE_B","SR22_BASE_C","SR22_BASE_D"):
        for side in ("L100","R100"):
            key=case+"_Roll_"+side
            if key in rb and key in ra:
                lines.append(f"| {key} | {f(math.degrees(val(rb[key],'peak_roll_rad_s')),2)} | {f(math.degrees(val(ra[key],'peak_roll_rad_s')),2)} | {ra[key]['status']} |")
    lines += ["", "## Geometry and propeller attribution", "",
              "Mirror checks compare authored panel identifiers, areas, normals, chords and force points. The rigid-body CG is on the centreline. The propeller hub has a separate 0.895 mm lateral offset. The diagnostics transfer moments to a centred CG without moving any physical point. Left/right tail wash follows the corresponding wing. Local airflow uses actual atmospheric density and air-relative velocity including the panel angular-rate contribution.",
              "", "Propeller audit stages are 0 isolated, 1 thrust only, 2 plus shaft reaction, 3 plus axial wash at unchanged neutral surfaces, and 4 the accepted full path with longitudinally trimmed surfaces. Positive shaft reaction about body +Z rolls left and enters only once. The stage 3-to-4 change includes the trim deflection; the group file retains all contributions.",
              "", "| Case | Stage | Roll (N·m) | Yaw (N·m) | Shaft reaction body Z (N·m) |",
              "|---|---:|---:|---:|---:|"]
    for r in moment_rows:
        lines.append(f"| {r['case']} | {r['stage']} | {f(val(r,'roll_Nm'))} | {f(val(r,'yaw_Nm'))} | {f(val(r,'shaft_reaction_body_Z_Nm'))} |")
    wing_rows={r["panel"]:r for r in read(rev/"WingPanelGeometry.csv") if r["vertex"]=="0"}
    area=lambda surface: sum(val(r,"area_m2") for r in wing_rows.values() if r["surface"]==surface)
    lhs,rhs=area("Left wing"),area("Right wing")
    lht,rht=area("Left tail"),area("Right tail")
    wing_groups=[r for r in read(rev/"PropellerMomentBreakdown.csv")
                 if r["case"]=="SR22_BASE_A" and r["stage"]=="0" and r["group"] in ("Left wing","Right wing")]
    wing_roll=sum(val(r,"roll_Nm") for r in wing_groups)
    wing_lift_delta=val(wing_groups[0],"FY_N")-val(wing_groups[1],"FY_N")
    lines += ["", f"Summed actual panel areas are {lhs:.6f} / {rhs:.6f} m² for left/right wing and "
              f"{lht:.6f} / {rht:.6f} m² for left/right tail. At full propeller isolation in cruise A the wing vertical "
              f"load difference is {wing_lift_delta:.3f} N, while the wing pair leaves {wing_roll:.3f} N·m of roll. "
              "The authored spanwise force points and discrete panel loads leave a small baseline asymmetry. "
              "This is much smaller than shaft reaction. Symmetry is approximate; the report makes no geometry correction.", "",
              "P-factor, wake swirl and gyroscopic precession are physically real. The SR22 blade-strip model has axial inflow only. It lacks an azimuthal load map, measured wake swirl and reliable polar rotor inertia for gyroscopic loads. These effects remain unmodelled. The engine, governor, signed windmilling drag and axial wash are preserved.", "",
              "## Mode and derivative validation", "",
              "Derivative normalization uses true q, S=13.46165 m², b=11.67 m and working chord S/b≈1.154 m. The archived Cm uses √S and remains available in matrix exports. Differencing uses 0.25 and 0.50 degree or degree/s steps converted to radians. Pitch uses +body X, conventional roll and yaw use −body Z and −body Y.",
              "", "The mode analysis uses dimensional load derivatives with Iroll=1,800, Iyaw=4,650 and Ipitch=3,000 kg·m². Reconstructing dL/dp from Cl_p uses qSb²/(2V). The panel code computes ω × (panel−CG) once. Direct 60 Hz nonlinear early roll decay checks the short time constant; the fit includes timestep and modal coupling.",
              "", "| Case | Local roll time (s) | Nonlinear first 0.1 s (s) | Dimensional dL/dp (N·m per rad/s) |",
              "|---|---:|---:|---:|"]
    for case,damp,restore,linear,fit,_,_ in rates:
        lines.append(f"| {case} | {linear} | {f(fit,5)} | {f(damp,1)} |")
    lines += ["", "The mode CSVs include Dutch roll, spiral, short period and phugoid estimates. These are reduced-order values about the longitudinally trimmed simulator states, with shaft and wake treated quasi-steadily. A growing spiral remains possible; nothing artificially damps it. The nonlinear record is the independent check for each disturbance and retains guard or limiter intervention.",
              ""]
    lines += ["## Corrected climb and glide comparisons", "",
              "The extended climb and glide evaluations used the same contaminated test object as the old cruise matrix. "
              "Fresh geometry changes their load evaluation even though the propeller blade and governor grids are unchanged. "
              "The revised flight grid supersedes the old glide figures.",
              "", "| Power mode | Accepted converged | Revised converged | 1,600 kg, 92 kt IAS proxy glide ratio, before / after |",
              "|---|---:|---:|---|"]
    old_glide=read(prev/"ClimbGlidePerformance.csv")
    new_glide=read(rev/"ClimbGlidePerformance.csv")
    for drive in ("Climb","Idle descent","Windmill","Locked rotor"):
        old_rows=[r for r in old_glide if r["mode"]==drive]
        new_rows=[r for r in new_glide if r["mode"]==drive]
        old_match=next(r for r in old_rows if val(r,"mass_kg")==1600 and val(r,"IAS_proxy_kt")==92)
        new_match=next(r for r in new_rows if val(r,"mass_kg")==1600 and val(r,"IAS_proxy_kt")==92)
        ratio="—" if drive=="Climb" else f"{f(val(old_match,'glide_ratio'),2)} / {f(val(new_match,'glide_ratio'),2)}"
        lines.append(f"| {drive} | {count(old_rows,'Converged')}/{len(old_rows)} | {count(new_rows,'Converged')}/{len(new_rows)} | {ratio} |")
    lines += ["", "## Verification and limits", "",
              f"- Manifest outcomes {dict(statuses)}. This count includes trim rows, fixed tests, integrated runs, retained guards and skips.",
              f"- Solver consistency {dict(consistency)}. Wings-level convergence for original fixed-state references {sum(r['status']=='Converged' for r in solved)}/6.",
              f"- Panel mirror results {dict(Counter(r[-1] for r in geometry))}. The raw geometry and grouped forces support independent checks.",
              f"- Deterministic repeat {dict(dcounts)}. Other aircraft comparison {dict(rcounts)}. Airbus validation, scheduling and lateral batches ran; Harrier is included in the lateral diagnostics. Audi received a static scope check only.",
              "- The flight grid repeats Stage 1 climb, idle, windmill and locked-rotor cases at 3,000 ft. The handbook glide comparison is approximate because its published condition is 3,600 lb at 10,000 ft. The separate propeller-only grid includes 10,000 ft.",
              "- The native recording CTest and SR22 BIN v6 replay/seek fixture exercise the unchanged serialization. BIN retains actual elevator angle, RPM and propeller phase. The spring-neutral control position remains live-only.",
              "- F11, cockpit and MP4 compiled. No visual inspection or certified flight validation is claimed. Wheel contact is unchanged.",
              "- Integration points are SR22RigidBody.cpp, FlightCalibration.cpp, A380LateralCalibration.inl, SR22Calibration.inl and SR22Stage2Calibration.inl.",
              "- References and limitations are in ReferenceSources.md.", ""]
    (out/"EngineeringReport.md").write_text("\n".join(lines),encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("baseline",type=Path)
    parser.add_argument("--report-only",action="store_true")
    args=parser.parse_args()
    out,baseline=args.output.resolve(),args.baseline.resolve()
    before_files(out,baseline)
    deterministic=check_determinism(out)
    compare_case_tables(out)
    flight_modes(out)
    geometry=geometry_audit(out)
    rates=derivative_checks(out)
    regressions=cross_aircraft(out,baseline)
    statuses=manifest(out)
    for source,dest in (("CruiseTrimAndEquilibrium","CruisePerformanceMatrix"),("ApproachTrimAndEquilibrium","ApproachMatrix"),
                        ("EquilibriumFollowup/EquilibriumTrajectories","DynamicTestSummary"),
                        ("SolverConsistencyAudit","SolverConsistencyAudit"),("PitchTrimAuthority","PitchTrimAuthority"),
                        ("LateralEquilibrium","LateralEquilibrium"),("PropellerMomentBreakdown","PropellerMomentBreakdown"),
                        ("ControlAuthorityComparison","ControlAuthorityComparison")):
        shutil.copyfile(out/f"Revised/{source}.csv",out/f"{dest}.csv")
    engineering_report(out,baseline,statuses,deterministic,regressions,geometry,rates)
    exact=[]
    for rel in ("SR22/BaselineTrim.csv","SR22/ApproachMatrix.csv","SR22/AerodynamicSweeps.csv","SR22/RollAuthority.csv",
                "PropellerFixedStateTests.csv","PropellerGovernorTests.csv","ClimbGlidePerformance.csv"):
        prior=baseline/"Revised"/rel
        revised=out/"Revised"/rel
        outcome=("Byte identical",0,0) if filecmp.cmp(prior,revised,shallow=False) else compare(prior.read_bytes(),revised)
        exact.append((rel,*outcome))
    write(out/"AcceptedSR22Comparison.csv",("file","status","changed_fields","max_numeric_delta"),exact)
    with (out/"EngineeringReport.md").open("a",encoding="utf-8") as report:
        report.write("\n## Accepted SR22 archive comparison\n\n")
        report.write("| Source | Outcome | Changed fields | Maximum numeric difference |\n|---|---|---:|---:|\n")
        for name,status,changes,delta in exact:
            report.write(f"| {name} | {status} | {changes} | {delta} |\n")
        report.write("\nThe approach summary status changes deliberately identify the trim-limited cases. "
            "Transient results can change when pilot elevator and nonzero trim are combined. "
            "The neutral clean-wing, high-lift, propulsion and direct aileron comparisons are retained above and in the raw data.\n")
    (out/"ReferenceSources.md").write_text("""# Sources and applicability

- FAA TCDS A00009CH documents the SR22, IO-550-N and control travel. Project mass and geometry are unchanged. [FAA type certificate](https://drs.faa.gov/api/content/alf/0f0df675-6bb5-4f48-b9a4-357196605dcb)
- Cirrus POH 13772-004 documents electric repositioning of a compression-spring neutral and the normally aspirated glide case. The simulator trim is equivalent elevator neutral, not measured cartridge displacement. [Cirrus POH](https://cfi.thomas-daniel.com/POH/pdf/SR22_G5_Perspective.2013-02-01.pdf)
- FAA PHAK describes shaft reaction, asymmetric blade loading and helical slipstream. It does not supply SR22 wake maps. [FAA handbook](https://www.faa.gov/sites/faa.gov/files/pilot_handbook_1.pdf)
- Accepted numerical comparisons use the local Stage 1 archive identified in BatchInfo.txt.
""",encoding="utf-8")
    (out/"DataDictionary.md").write_text("""# Data dictionary

CSV header suffixes give units. Body axes are X right, Y up and Z aft; pitch is +X, conventional roll and yaw are −Z and −Y. The longitudinal force residuals include gravity and propulsion. Side force is body X. Positive pilot/trim angle denotes nose-up demand, while positive actual elevator angle uses the imported hinge's opposite sign.

IAS proxy uses density scaling equivalent to EAS. Cruise input is TAS and approach input is the density-scaled proxy. Neither is calibrated CAS. Cm_legacy uses √S as its length reference. Derivative Cm uses the working chord S/b. Angular rates are rad/s in telemetry and degrees/s for requested fixed disturbances. Blank values are unavailable or inapplicable.

Matrix tables contain a longitudinal row for each condition and a separate full-equilibrium result where attempted. Use lateral_status to distinguish them. The six residual columns are along, normal, side, pitch, roll and yaw. Stall margin is angular distance from a fixed-control sample peak.

DynamicTestSummary contains matched undisturbed launches. The broader transient matrix is Revised/SR22DynamicSummary.csv. TestManifest links scenario outcomes to source tables and lines. Model polar AoA is local flow AoA plus the hinge response, distinct from actual elevator angle.

PropellerMomentBreakdown reports original and centreline-transferred moment arms. The row stage identifies the enabled paths. Determinism excludes host timing. ReviewOmissions lists raw and repeat files retained only in the full archive.
""",encoding="utf-8")
    (out/"BatchInfo.txt").write_text(f"Configuration: RelWithDebInfo\nPhysics: 60 Hz\nNominal telemetry: 20 Hz\nBalanced roll telemetry: 60 Hz\nAccepted baseline: {baseline}\n"
        "Commands: --sr22-calibration (twice), --calibration-batch, --airbus-spoiler-scheduling, --a320-lateral-calibration, --a380-lateral-calibration\n"
        "Source and SDK revisions: InitialGitStatus.txt\n",encoding="utf-8")
    if not args.report_only:
        package(out)


if __name__=="__main__":
    main()
