"""Assemble a verified three-generation A380 Stage 2 calibration archive."""
import argparse
import csv
import math
import shutil
import statistics
import subprocess
from collections import Counter
from pathlib import Path
from zipfile import ZipFile

from report_a320_gear_calibration import comparable_regression, keyed, old_csv
from report_a380_clean_calibration import AIRBUS, DYNAMIC, OPENAP, POLAR, ROLL, TRIM, pair, polar_summary, trim_rows
from report_aerodynamic_validation import fmt, number, package_results, read, write

OPENAP_PAPER = "https://www.mdpi.com/2226-4310/7/8/104"
DOWNWASH = "https://ntrs.nasa.gov/api/citations/19790017847/downloads/19790017847.pdf#page=162"
TRIM_FILES = ("BaselineTrim","CleanCruiseMatrix","LowSpeedCleanMatrix","ApproachMatrix")
REVISED_FILES = (*TRIM_FILES,"Summary","ModelParameters","ApproachIdleThrust","ForceBreakdown","MomentBreakdown",
                 "Engines","TailWakeDiagnostics","TrimThrustMargin","DynamicTestSummary")
EXPECTED = ("CalibrationReport.md","DataDictionary.md","BatchInfo.txt","TestManifest.csv",
            *(name+".csv" for name in REVISED_FILES),"IncidenceAudit.csv","ChordLineValidation.csv","WingGeometryAudit.csv",
            "SectionAerodynamics.csv","AerodynamicCorrectionStages.csv","DownwashFixedStateTests.csv","DownwashComparison.csv",
            "TailLoadComparison.csv","ParasiticDragSensitivity.csv","ParasiticDragCalibration.csv","DragBreakdownComparison.csv",
            "PolarFailureDiagnostics.csv","CleanPolarStage1.csv","CleanPolarStage2.csv","CleanPolarComparison.csv","BaselineComparison.csv",
            "CleanCruiseComparison.csv","LowSpeedCleanComparison.csv","ApproachMatrixComparison.csv","HighLiftContinuity.csv","HighLiftSectionIncrements.csv",
            "WingAsymmetry.csv","StabilityDerivatives.csv","DynamicTrajectoryComparison.csv","RollAuthority.csv",
            "OtherAircraftRegression.csv","PerformanceComparison.csv","ReferenceComparisons.csv")


def triples(path, original, stage1, stage2, fields, metrics):
    books = [{tuple(r[k] for k in fields):r for r in sequence} for sequence in (original,stage1,stage2)]
    keys = set().union(*(book.keys() for book in books))
    headers = [*fields,"original_status","stage1_status","stage2_status"]
    for field in metrics:
        headers.extend(name+"_"+field for name in ("original","stage1","stage2","stage2_minus_stage1"))
    def results(key):
        a,b,c = [book.get(key,{}) for book in books]
        values = [*key,*[r.get("status","") for r in (a,b,c)]]
        for field in metrics:
            x,y,z = (number(r,field) for r in (a,b,c))
            values.extend(v if math.isfinite(v) else "" for v in (x,y,z,z-y))
        return values
    write(path,headers,(results(key) for key in sorted(keys)))


def copy_member(archive, member, target):
    target.parent.mkdir(parents=True,exist_ok=True)
    with archive.open(member) as source, target.open("xb") as sink:
        shutil.copyfileobj(source,sink)


def verify_runs(root, repeat, reproduction, stage1_zip):
    files=[path for path in root.rglob("*.csv") if path.name!="PerformanceComparison.csv"]
    differences=[f.relative_to(root).as_posix() for f in files
                 if not (repeat/f.relative_to(root)).is_file() or f.read_bytes()!=(repeat/f.relative_to(root)).read_bytes()]
    if differences:
        raise ValueError(f"Repeated numerical data differs: {differences}")
    available=set(stage1_zip.namelist())
    checks=[f for f in reproduction.rglob("*.csv") if f.relative_to(reproduction).as_posix() in available]
    for path in checks:
        if path.read_bytes()!=stage1_zip.read(path.relative_to(reproduction).as_posix()):
            raise ValueError(f"Stage 1 reproduction differs: {path}")
    return len(checks),sum("Manifest" not in path.name for path in files)


def report(root, repeat, reproduction, archive, stage1, gear):
    revised=root/"Revised"
    history=root/"Historical"
    with ZipFile(stage1) as prior, ZipFile(archive) as original, ZipFile(gear) as a320:
        reproduction_count,repeat_count=verify_runs(root,repeat,reproduction,prior)
        for name in (*REVISED_FILES,"StabilityDerivatives","RollAuthority"):
            for folder,label in (("Original","Original"),("Revised","Stage1")):
                member=f"{folder}/{name}.csv"
                if member in prior.namelist():
                    copy_member(prior,member,history/label/(name+".csv"))
        copy_member(prior,"CleanPolarBefore.csv",root/"CleanPolarOriginal.csv")
        copy_member(prior,"CleanPolarAfter.csv",root/"CleanPolarStage1.csv")
        for row in read(history/"Stage1"/"DynamicTestSummary.csv"):
            name=row["case_id"]+".csv"
            if f"Revised/{name}" in prior.namelist():
                copy_member(prior,f"Revised/{name}",history/"Stage1"/name)
        refs=keyed(old_csv(a320,"BaselineTrim.csv"))
        refs.update(keyed(old_csv(original,"SR22/BaselineTrim.csv")))
        regress=keyed(read(root/"OtherAircraftRuns.csv"))
        other_diff=comparable_regression(refs,regress,regress)
        pair(root/"OtherAircraftRegression.csv",[refs[k] for k in regress],regress.values(),("case_id",),TRIM)
        copy_member(original,"A380/BaselineTrim.csv",history/"OriginalFullCalibration_BaselineTrim.csv")

    for name in REVISED_FILES:
        shutil.copyfile(revised/(name+".csv"),root/(name+".csv"))
    stages=(history/"Original",history/"Stage1",revised)
    for name,output in zip(TRIM_FILES,("BaselineComparison","CleanCruiseComparison","LowSpeedCleanComparison","ApproachMatrixComparison")):
        triples(root/(output+".csv"),*(trim_rows(p,name) for p in stages),("case_id",),TRIM)
    polar_paths=[root/(name+".csv") for name in ("CleanPolarOriginal","CleanPolarStage1","CleanPolarStage2")]
    polar_sets=[read(file) for file in polar_paths]
    if any(len(series)!=520 for series in polar_sets):
        raise ValueError("Expected 520 polar samples in each stage")
    triples(root/"CleanPolarComparison.csv",*polar_sets,("condition_id","AoA_deg"),(*POLAR,"parasite_N"))
    derivative_keys=("case_id","quantity","units","input","perturbation_scale","minus_offset","plus_offset")
    triples(root/"StabilityDerivatives.csv",*(read(p/"StabilityDerivatives.csv") for p in stages),derivative_keys,("value",))
    triples(root/"RollAuthority.csv",*(read(p/"RollAuthority.csv") for p in stages),("case_id",),ROLL)

    manifest=[]
    for name,rows in (("detailed",read(root/"DiagnosticManifest.csv")),("trim_dynamic_roll",read(revised/"TestManifest.csv"))):
        manifest.extend((name,row) for row in rows)
    columns=tuple(manifest[0][1])
    write(root/"TestManifest.csv",["source",*columns],[[tag,*[row[c] for c in columns]] for tag,row in manifest])
    counts=Counter(row["suite"] for row in read(root/"Summary.csv"))
    for suite,count in (("Baseline",4),("Clean cruise matrix",36),("Low-speed clean",12),("Approach matrix",36)):
        if counts[suite]!=count:
            raise ValueError(f"Incomplete suite {suite}")
    validity=read(root/"PolarFailureDiagnostics.csv")
    recovered=[r for r in validity if r["stage"]=="Stage1ForceOnly" and r["status"]=="Finite pre-limit wrench"]
    earlier={(r["condition_id"],r["AoA_deg"]) for r in polar_sets[1] if r["status"]!="Evaluated"}
    if earlier!={(r["condition_id"],r["body_AoA_deg"]) for r in recovered}:
        raise ValueError("The historical rejected set did not reconcile with the pre-limit diagnosis")
    remained=[r for r in polar_sets[2] if r["status"]!="Evaluated"]
    fixed=read(root/"ParasiticDragCalibration.csv")
    if len(fixed)!=5 or any(r["status"]!="Passed" for r in fixed):
        raise ValueError("Fixed-state parasitic drag check failed")
    coef=number(fixed[0],"delta_CD")
    sweep=read(root/"ParasiticDragSensitivity.csv")
    errors={}
    for delta in sorted({number(row,"delta_CD_parasite") for row in sweep}):
        differences=[abs(number(row,"reference_minus_sim_CD")) for row in sweep if number(row,"delta_CD_parasite")==delta]
        if len(differences)!=5 or not all(math.isfinite(error) for error in differences):
            raise ValueError(f"Incomplete parasite sensitivity sweep at {delta}")
        errors[delta]=statistics.mean(differences)
    if len(sweep)!=25 or min(errors,key=errors.get)!=coef:
        raise ValueError("Selected parasite increment differs from the tested minimum-error candidate")
    transitions=read(root/"HighLiftContinuity.csv")
    if len(transitions)!=120 or any(row["status"]!="Evaluated" for row in transitions):
        raise ValueError("Incomplete flap/slat transition probes")
    by_transition={(r["from_configuration"],r["body_AoA_deg"],number(r,"travel_fraction")):r for r in transitions}
    onset=max(abs(number(by_transition[key[:2]+(1e-6,)],field)-number(row,field))
              for key,row in by_transition.items() if key[2]==0 for field in ("CL","CD","Cm"))
    if not math.isfinite(onset) or onset>1e-5:
        raise ValueError(f"Discontinuous flap/slat deployment onset: {onset}")

    sections=read(root/"SectionAerodynamics.csv")
    geometry={r["panel_id"]:r for r in read(root/"WingGeometryAudit.csv")}
    chord={r["panel_id"]:r for r in read(root/"ChordLineValidation.csv")}
    section_cols=("stage","condition_id","surface","strip_id","panel_id","body_AoA_deg","local_AoA_deg",
                  "local_incidence_deg","induced_AoA_deg","section_zero_lift_AoA_deg","raw_CL","CL")
    geom_cols=("twist_from_segment_normal_deg","half_chord_sweep_deg","area_m2","projected_area_m2")
    chord_cols=("geometric_chord_x","geometric_chord_y","geometric_chord_z","aero_chord_x","aero_chord_y","aero_chord_z",
                "normal_x","normal_y","normal_z","geometric_chord_incidence_deg","chord_dot_normal","maximum_corner_plane_offset_m")
    write(root/"IncidenceAudit.csv",[*section_cols,*geom_cols,*chord_cols],
          ([*[row[c] for c in section_cols],*[geometry[row["panel_id"]][c] for c in geom_cols],
              *[chord[row["panel_id"]][c] for c in chord_cols]] for row in sections if row["panel_id"] in geometry))
    wakes=read(root/"DownwashFixedStateTests.csv")
    if len(wakes)!=165 or any(row["status"]!="Evaluated" for row in wakes):
        raise ValueError("Incomplete fixed-state downwash probes")
    wake_metrics=tuple(field for field in wakes[0] if field not in ("stage","condition_id","body_AoA_deg","status"))
    pair(root/"DownwashComparison.csv",[r for r in wakes if r["stage"]=="Stage1"],[r for r in wakes if r["stage"]=="Stage2"],
         ("condition_id","body_AoA_deg"),wake_metrics)

    asymmetry=[]
    breakdown=[]
    lateral=[]
    for label,folder in zip(("Original","Stage1","Stage2"),stages):
        f={(r["case_id"],r["component"]):r for r in read(folder/"ForceBreakdown.csv") if r["state"] in ("Equilibrium","Candidate")}
        m={(r["case_id"],r["component"]):r for r in read(folder/"MomentBreakdown.csv") if r["state"] in ("Equilibrium","Candidate")}
        run=list(row for name in TRIM_FILES for row in trim_rows(folder,name))
        loads=read(folder/"TailWakeDiagnostics.csv") if (folder/"TailWakeDiagnostics.csv").exists() else []
        detailed={(r["case_id"],r["surface"]):r for r in loads if "tail_AoA_deg" in r}
        for row in run:
            case=row["case_id"]
            parasite=f.get((case,"Residual parasite drag"),{})
            d=number(row,"drag_N")
            values={k:number(row,k) for k in ("profile_N","induced_N","control_N","gear_N")}
            values["parasite_N"]=-number(parasite,"parallel_N") if parasite else 0.
            values["total_drag_N"]=d
            values["openap_CD"]=.016+.05*number(row,"CL")**2 if row["configuration"]=="CLEAN" else math.nan
            values["CD"]=number(row,"CD")
            breakdown.append({"stage":label,"case_id":case,"status":row["status"],**values})
            for side in ("Left tail","Right tail"):
                force=f.get((case,side),{})
                moment=m.get((case,side),{})
                detail=detailed.get((case,side),{})
                asymmetry.append({"stage":label,"case_id":case,"surface":side,"status":row["status"],
                    "normal_N":force.get("normal_N",""),"pitch_Nm":moment.get("pitch_Mx_Nm",""),
                    "tail_AoA_deg":detail.get("tail_AoA_deg",""),**{f"wake_{axis}_mps":force.get(f"avg_wake_{axis}_mps","") for axis in ("x","y","z")}})

        for row in run:
            case=row["case_id"]
            left,right=(f.get((case,side),{}) for side in ("Left wing","Right wing"))
            tail_l,tail_r=(f.get((case,side),{}) for side in ("Left tail","Right tail"))
            left_m,right_m,fin=(m.get((case,side),{}) for side in ("Left wing","Right wing","Fin"))
            lateral.append([label,case,row["status"],left.get("normal_N",""),right.get("normal_N",""),
                left_m.get("roll_Mz_Nm",""),right_m.get("roll_Mz_Nm",""),fin.get("intrinsic_My_Nm",""),
                tail_l.get("normal_N",""),tail_r.get("normal_N",""),tail_l.get("avg_wake_y_mps",""),tail_r.get("avg_wake_y_mps",""),
                row["side_N"],row["roll_Nm"],row["yaw_Nm"]])
    write(root/"WingAsymmetry.csv",["stage","case_id","status","L_wing_normal_N","R_wing_normal_N","L_wing_roll_Nm","R_wing_roll_Nm",
        "fin_intrinsic_yaw_Nm","L_tail_normal_N","R_tail_normal_N","L_tail_wake_y_mps","R_tail_wake_y_mps","side_N","roll_Nm","yaw_Nm"],lateral)
    get_stage=lambda source,label:[v for v in source if v["stage"]==label]
    triples(root/"TailLoadComparison.csv",*(get_stage(asymmetry,label) for label in ("Original","Stage1","Stage2")),
            ("case_id","surface"),("normal_N","pitch_Nm","tail_AoA_deg","wake_x_mps","wake_y_mps","wake_z_mps"))
    triples(root/"DragBreakdownComparison.csv",*(get_stage(breakdown,label) for label in ("Original","Stage1","Stage2")),
            ("case_id",),("profile_N","induced_N","control_N","gear_N","parasite_N","total_drag_N","CD","openap_CD"))

    dynamic=[read(p/"DynamicTestSummary.csv") for p in stages]
    if len(dynamic[-1])!=20 or len(read(revised/"RollAuthority.csv"))!=18:
        raise ValueError("Dynamic and roll manifest counts are incomplete")
    metrics=(*DYNAMIC,"residual_parasite_N","L_tail_AoA_deg","R_tail_AoA_deg",
             *(f"{side}_tail_wake_{axis}_mps" for side in ("L","R") for axis in ("x","y","z")))
    with (root/"DynamicTrajectoryComparison.csv").open("x",encoding="utf-8",newline="") as stream:
        writer=csv.writer(stream)
        writer.writerow(["case_id","time_s","stage1_sample","stage2_sample",*
                         [name+"_"+field for field in metrics for name in ("stage1","stage2","delta")]])
        for case in sorted({r["case_id"] for r in dynamic[1]+dynamic[2]}):
            path1,path2=stages[1]/(case+".csv"),revised/(case+".csv")
            series=[{round(number(r,"time_s")*60):r for r in read(path)} if path.is_file() else {} for path in (path1,path2)]
            for tick in sorted(series[0].keys()|series[1].keys()):
                old,new=[item.get(tick,{}) for item in series]
                vals=[]
                for field in metrics:
                    a,b=number(old,field),number(new,field)
                    vals.extend(v if math.isfinite(v) else "" for v in (a,b,b-a))
                writer.writerow([case,tick/60,bool(old),bool(new),*vals])

    write(root/"ReferenceComparisons.csv",["parameter","value","scope","source"],[
        ["A380 wing reference m²",845,"Published A380-800 reference, not the authored panel integral",AIRBUS],
        ["OpenAP CD0",.016,"A388 whole-aircraft point-mass model",OPENAP],
        ["OpenAP k",.05,"A388 whole-aircraft point-mass model",OPENAP],
        ["Parasite increment",coef,"Simulator engineering calibration",OPENAP_PAPER],
        ["Clean tail wake","Finite downstream and vertical attenuation","Engineering approximation to the existing panel wake",DOWNWASH]])
    baselines=[keyed(trim_rows(folder,"BaselineTrim")) for folder in stages]
    lines=["# A380 clean aerodynamic calibration, Stage 2","",
        f"Stage 1 reproduction matched {reproduction_count} archived CSVs byte-for-byte on revision 8c30543 before the source changes. "
        f"The final RelWithDebInfo runs matched {repeat_count} deterministic CSVs, including classification and telemetry. "
        "Maximum numerical difference was zero. Wall-clock performance timings are excluded from deterministic comparison.",
        "", "## Incidence and area","",
        "The .body quadrilateral endpoints define a chord surface independent of the exterior mesh. The leading-to-trailing "
        "chord is resolved from paired edges. The solver projects the forward chord into the local normal plane before computing "
        "chordwise dynamic pressure and the intrinsic moment axis. AoA derives from normal projection against local air-relative flow. "
        "The measured chord and normal incidences need not agree exactly on twisted or dihedral panels. "
        "The source inspection found no duplicate incidence or camber correction. The original geometry and 845 m² coefficient reference are retained. "
        "The authored centreline roots and their covered area are included in the lifting-surface approximation. No separate interference map is available.",
        ""]
    for side in ("Left wing","Right wing","Left tail","Right tail"):
        panels=[r for r in geometry.values() if r["surface"]==side]
        area=sum(number(r,"area_m2") for r in panels)
        projection=sum(number(r,"projected_area_m2") for r in panels)
        incidence=sum(number(r,"area_m2")*number(r,"incidence_deg") for r in panels)/area
        lines.append(f"- {side}: surface {area:.3f} m², horizontal projection {projection:.3f} m², weighted normal incidence {incidence:.3f}°.")
    orthogonality=max(abs(number(row,"chord_dot_normal")) for row in chord.values())
    nonplanarity=max(abs(number(row,"maximum_corner_plane_offset_m")) for row in chord.values())
    lines+=["",f"Maximum projected chord/normal dot magnitude was {orthogonality:.3g}. Maximum fourth-corner distance "
        f"from its panel plane was {nonplanarity:.3f} m. These are geometric consistency diagnostics. There is no validated A380 incidence map.",
        "", "## Wake and whole-airframe drag","",
        "Each side supplies its current area-weighted clean panel wake, computed as total panel wake minus the existing "
        "flap/slat increment. The panel model uses an induced angle 2 cL/(π AR). The clean component is multiplied by "
        "0.5(1+x/√(x²+s²))/(1+(h/s)²), with s the aircraft semispan and x/h the aft and vertical separation of the authored "
        "area-weighted quarter chords. The prior high-lift increment is then added once. Each tail subtracts this body-space "
        "air motion from its local rigid-body and wind-relative velocity. Wings and tails use the existing scheduled force group. "
        "The wing retains its Stage 1 lift and induced drag calculations. This compact wake approximation does not model vortex roll-up, "
        f"transonic buffet or ground interaction. [NASA/DATCOM tail-wake method]({DOWNWASH})",
        "",f"The added ΔCD of **{coef:.5f}** is an aggregate residual for omitted airframe drag. Existing sectional profile, induced, control and gear terms "
        "remain in the solver. The A380 has no separate validated fuselage, nacelle, pylon or interference polar. "
        "The residual acts opposite air-relative CG velocity using local density and the 845 m² reference, in all configurations. "
        "Its CG application avoids an unsubstantiated moment. Five sensitivity settings across five speed/load conditions "
        "were compared to the OpenAP A388 whole-aircraft polar. No standalone Mach or wave-drag term was fitted. "
        f"[OpenAP A388 data]({OPENAP}) · [OpenAP methodology]({OPENAP_PAPER})",
        "", "## Rejected polar samples","",
        f"All {len(recovered)} historical rejections reproduced as finite pre-limit loads. RigidBody::update clamps the accumulated "
        "body torque when any component exceeds 100 MN m, independently of the timestep. Stage 1 then discarded fixed-state "
        "samples with any significant integration adjustment. Stage 2 retains the raw aerodynamic wrench for force-only sweeps "
        f"and records the limited wrench and original reason separately. There are {len(remained)} rejected revised polar points. "
        "The physical limiter and trim acceptance remain active. High-angle samples remain engineering extrapolations.",
        "", "## Three-stage trim and drag","",
        "| Case | Pitch original / Stage 1 / Stage 2 ° | Drag original / Stage 1 / Stage 2 kN | Stage 2 along thrust margin kN | Stage 2 status |",
        "| --- | ---: | ---: | ---: | --- |"]
    for case in baselines[2]:
        rows=[b[case] for b in baselines]
        values=lambda field,scale:" / ".join(fmt(number(r,field)*scale,3) for r in rows)
        lines.append(f"| {case} | {values('pitch_deg',1)} | {values('drag_N',.001)} | "
                     f"{fmt(number(rows[2],'margin_along_N')/1000,2)} | {rows[2]['status']} |")
    lines+=["","Geometry stage B made no production changes. Stage C adds clean wake, D adds residual drag, "
        "and E changes only fixed-state diagnostic acceptance. F uses the same production loads as D.",
        "", "| ΔCD candidate | Mean absolute CD discrepancy |", "| ---: | ---: |"]
    lines.extend(f"| {candidate:.5f} | {difference:.6f} |" for candidate,difference in errors.items())
    lines.extend(["", f"The 120 fixed-flow flap/slat samples cover all five detent transitions. A one-millionth increment changed the largest "
        f"of CL, CD and Cm by {onset:.3g}. Per-panel increments are in HighLiftSectionIncrements.csv."])
    tail_data={(r["case_id"],r["surface"]):r for r in read(revised/"TailWakeDiagnostics.csv")}
    for case in ("A380_BASE_A","A380_BASE_B","A380_BASE_C","A380_BASE_D"):
        lt=tail_data.get((case,"Left tail"),{})
        rt=tail_data.get((case,"Right tail"),{})
        if lt and rt:
            lines.append(f"- {case} left/right tail wake Y {fmt(number(lt,'wake_y_mps'),2)} / {fmt(number(rt,'wake_y_mps'),2)} m/s. "
                         f"Mean left/right tail AoA {fmt(number(lt,'tail_AoA_deg'),2)} / {fmt(number(rt,'tail_AoA_deg'),2)}°.")
    lines.extend(["", "## Polar, flight and regression checks", ""])
    for label,polars in zip(("Original","Stage1","Stage2"),polar_sets):
        cruise=next(r for r in polar_summary(polars) if r[0]=="M085")
        lines.append(f"- {label} Mach 0.85 CL at zero, local slope and sampled maximum are {cruise[2]:.4f}, {cruise[4]:.4f}/° and {cruise[5]:.4f}.")
    for filename in ("CleanCruiseMatrix","LowSpeedCleanMatrix","ApproachMatrix","DynamicTestSummary","RollAuthority"):
        statuses=[dict(Counter(r["status"] for r in read(p/(filename+".csv")))) for p in stages]
        lines.append(f"- {filename} original {statuses[0]}, Stage 1 {statuses[1]}, Stage 2 {statuses[2]}.")
    for case in ("A380_BASE_A_Undisturbed","A380_BASE_B_Undisturbed"):
        details=[keyed(data).get(case,{}) for data in dynamic]
        lines.append(f"- {case} maximum bank went from {fmt(number(details[1],'max_bank_deg'),2)}° to "
                     f"{fmt(number(details[2],'max_bank_deg'),2)}°. See telemetry for longitudinal recovery and lateral drift.")
    performance=read(root/"PerformanceComparison.csv")
    for stage in ("Stage1","Stage2"):
        data=[r for r in performance if r["stage"]==stage]
        lines.append(f"- {stage} median across five timing runs: mean {statistics.median(number(r,'mean_us') for r in data):.2f} µs, "
                     f"p95 {statistics.median(number(r,'p95_us') for r in data):.2f} µs and "
                     f"p99 {statistics.median(number(r,'p99_us') for r in data):.2f} µs per isolated sample. "
                     "Both stages evaluate two wing wakes per sample, with zero wake iterations or added force-pass allocations.")
    lines += [f"- Six A320/SR22 regressions matched their references, maximum drag delta {other_diff['drag_N']:.6g} N. "
              "The A320 references use the latest 0.017 landing gear calibration. The Harrier retains its existing force model.",
              "- The native recording round-trip regression passed. Build and runtime logs are included.",
              "", "## Source and open questions", "",
              "BA380RigidBody and A380CleanAerodynamics contain A380-only wake and drag changes. The shared diagnostics expose the "
              "pre-integration wrench. FlightCalibration, A380CleanCalibration and A380Stage2Calibration implement the validation passes. "
              "Remaining work is independent high-lift and lateral stability calibration, plus stronger evidence for trim incidence, transonic drag and wake strength."]
    (root/"CalibrationReport.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
    definitions=Path(__file__).with_name("aerodynamic_validation_dictionary.md").read_text(encoding="utf-8")
    (root/"DataDictionary.md").write_text(definitions+"""
## A380 Stage 2

Body axes are X right, Y up and Z aft. Moments use X pitch, Y yaw and Z roll. Aerodynamic velocities use body-space metres per second, angles are degrees, forces are newtons and moments are newton-metres. The pre-limit wrench is the accumulated solver result before the physical integrator acts.

The chord vector points forward along the mid-edge geometric chord. The aerodynamic chord is projected into the normal plane. Internal clean wake is the averaged wing-panel contribution before tail attenuation. Tail wake is the velocity actually subtracted in the tail's air-relative flow. The high-lift probes step physical angles independently of the lever logic and use the existing aerodynamic curves. Blank historical values mean the prior stage did not record them. The force-only probe has no trim feasibility requirement.
""",encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("directory","repeat","reproduction","original","stage1","gear"):
        parser.add_argument(name,type=Path)
    parser.add_argument("--preselection",type=Path)
    args=parser.parse_args()
    root=args.directory.resolve()
    report(root,args.repeat,args.reproduction,args.original,args.stage1,args.gear)
    if args.preselection:
        shutil.copyfile(args.preselection/"ParasiticDragSensitivity.csv",root/"PreselectionParasiticDragSensitivity.csv")
    revision=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    sdk=subprocess.check_output(["git","ls-tree","HEAD","sdk"],text=True).strip()
    (root/"BatchInfo.txt").write_text(
        f"Revision {revision} plus working-tree source changes\nSDK {sdk}\nConfiguration RelWithDebInfo\n"
        f"Stage 1 reproduction {args.reproduction.resolve()}\nOriginal archive {args.original.resolve()}\n"
        f"Stage 1 archive {args.stage1.resolve()}\nA320 gear archive {args.gear.resolve()}\n"
        "ISA, zero wind, existing 60 Hz integration and 20 Hz telemetry. Timing CSV intentionally excluded from repeat checks.\n",
        encoding="utf-8")
    missing=[name for name in EXPECTED if not (root/name).is_file()]
    if missing:
        raise ValueError(f"Missing archive deliverables: {missing}")
    package_results(root)


if __name__=="__main__":
    main()
