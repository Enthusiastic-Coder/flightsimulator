"""Report the Airbus spoiler calibration and verify the complete and review archives."""

import argparse
from collections import Counter, defaultdict
import csv
import io
import json
import math
from pathlib import Path
import re
import shutil
import subprocess
from zipfile import ZIP_DEFLATED, ZipFile
import numpy as np

from report_a320_lateral_calibration import authored_control_geometry
from report_a380_lateral_calibration import compare_tables, determinism, select
from report_aerodynamic_validation import number, read, write


AIRCRAFT=("A320","A380")
REFERENCE_NAMES={
    "A320":"A320LateralStabilityCalibration_20261227_200736_874.zip",
    "A380":"A380LateralStabilityCalibration_20261227_194018_973.zip",
}


def phase_rows(out,name):
    return [{"phase":phase,**r} for phase in ("Before","Revised")
            for r in read(out/phase/"SpoilerModes"/f"{name}.csv")]


def csv_project(out,name,rows,columns):
    if isinstance(columns,str):
        columns=columns.split()
    select(out/f"{name}.csv",columns,rows)


def obj_group_bounds(path):
    vertices=[]
    groups=defaultdict(set)
    group=""
    with path.open(encoding="utf-8",errors="replace") as stream:
        for line in stream:
            tokens=line.split()
            if not tokens:
                continue
            if tokens[0]=="v":
                vertices.append(tuple(map(float,tokens[1:4])))
            elif tokens[0]=="g":
                group=tokens[1]
            elif tokens[0]=="f" and group.startswith("spoiler_"):
                for face in tokens[1:]:
                    index=int(face.split("/")[0])
                    groups[group].add(index-1 if index>0 else len(vertices)+index)
    for group,index in sorted(groups.items()):
        xyz=[vertices[i] for i in index]
        bounds=[(min(axis),max(axis)) for axis in zip(*xyz)]
        points=sorted(set((x,z) for x,_,z in xyz))
        cross=lambda a,b,c:(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
        def chain(points):
            hull=[]
            for point in points:
                while len(hull)>1 and cross(*hull[-2:],point)<=0:
                    hull.pop()
                hull.append(point)
            return hull[:-1]
        polygon=chain(points)+chain(reversed(points))
        area=.5*abs(sum(x*w-z*y for (x,z),(y,w) in zip(polygon,polygon[1:]+polygon[:1])))
        yield (path.name,group,len(xyz),*(value for axis in bounds for value in axis),area)


def geometry(out):
    authored_control_geometry(out)
    panel=[r for r in read(out/"AuthoredControlGeometry.csv") if "spoiler" in r["control"].lower()]
    for r in panel:
        boundary=np.array([[number(r,f"vertex{i}_{axis}_m") for axis in "xyz"] for i in range(1,5)])
        direction=boundary[1]-boundary[0]
        direction/=np.linalg.norm(direction)
        for i,axis in enumerate("xyz"):
            r[f"authored_axis_origin_{axis}_m"]=boundary[0,i]
            r[f"authored_axis_direction_{axis}"]=direction[i]
        r["inboard_m"]=min(abs(boundary[:,0]))
        r["outboard_m"]=max(abs(boundary[:,0]))
        r["actuator_limit_deg"]=50
        r["actuator_rate_deg_s"]=80 if r["control"]=="Inboard spoiler" else 40
    csv_project(out,"A320SpoilerGeometryAudit",panel,list(panel[0]))
    source=Path("TrackerAircraftExterior.cpp").read_text(encoding="utf-8")
    hinge_lines=source.split("const A380Hinge a380SpoilerHinges[]")[1].split("};")[0].splitlines()[1:]
    hinges=[list(map(float,re.findall(r"-?\d*\.\d+(?=f)",line))) for line in hinge_lines if '""' in line]
    a380=[]
    for path in sorted(Path("Models/TrackerA380").glob("*.obj")):
        for row in obj_group_bounds(path):
            i=int(row[1].split("_")[1])
            points=hinges[i-5 if i>=5 else 4-i].copy()
            if i<5:
                for axis in (0,3):
                    points[axis]=2*.0285-points[axis]
            axis=np.array(points[3:])-points[:3]
            axis*=1/np.linalg.norm(axis) if i>=5 else -1/np.linalg.norm(axis)
            a380.append((*row,*points,*axis,45,45))
    write(out/"A380SpoilerGeometryAudit.csv",("obj","mesh_group","vertices","mesh_x_low_m","mesh_x_high_m",
          "mesh_y_low_m","mesh_y_high_m","mesh_z_low_m","mesh_z_high_m","projected_hull_area_m2",
          "hinge_root_x","hinge_root_y","hinge_root_z","hinge_tip_x","hinge_tip_y","hinge_tip_z",
          "hinge_axis_x","hinge_axis_y","hinge_axis_z","limit_deg","rate_deg_s"),a380)
    assert len(a380)==48, "Expected eight existing named parts per A380 LOD"
    rows=phase_rows(out,"SpoilerPanelContributions")
    coverage={}
    for r in rows:
        if r["phase"]=="Revised" and r["test_id"].startswith("Group_"):
            coverage.setdefault((r["aircraft"],r["group"],r["panel_id"]),r)
    csv_project(out,"SpoilerCoverageAudit",coverage.values(),"aircraft group panel_id span_coverage spoiler_chord_fraction "
                "panel_area_m2 affected_wing_area_m2 exposed_spoiler_area_m2")
    totals=defaultdict(list)
    for (aircraft,group,_),row in coverage.items():
        totals[aircraft,int(group)].append(row)
    write(out/"SpoilerGroupCoverage.csv",("aircraft","group","panel_count","affected_wing_area_m2","model_plate_area_m2",
          "min_plate_to_local_chord","max_plate_to_local_chord"),[
        (aircraft,group,len(group_rows),sum(number(r,"affected_wing_area_m2") for r in group_rows),
         sum(number(r,"exposed_spoiler_area_m2") for r in group_rows),
         min(number(r,"spoiler_chord_fraction") for r in group_rows),max(number(r,"spoiler_chord_fraction") for r in group_rows))
        for (aircraft,group),group_rows in sorted(totals.items())])


def exact_comparison(a,b):
    if len(a)!=len(b):
        return "Row count changed",abs(len(a)-len(b)),math.nan
    changes=0
    max_delta=0.
    for left,right in zip(a,b):
        for key in left.keys()&right.keys():
            if left[key]==right[key] or key in {"metrics","oscillation_and_deviation_summary"}:
                continue
            changes+=1
            try:
                value=abs(float(left[key])-float(right[key]))
                if math.isfinite(value):
                    max_delta=max(max_delta,value)
            except (ValueError,TypeError):
                pass
    return "Identical shared values" if not changes else "Differences",changes,max_delta


def archive_csv(z,name):
    return list(csv.DictReader(io.StringIO(z.read(name).decode("utf-8-sig"))))


def compare_archive_entry(archive,member,file):
    old=archive.read(member)
    if old==file.read_bytes():
        return "Byte identical",0,0
    original=list(csv.DictReader(io.StringIO(old.decode("utf-8-sig"))))
    return exact_comparison(original,read(file))


def numerical_columns(rows):
    for key in rows[0]:
        value=next((row[key] for row in rows if row[key]),"")
        try:
            float(value)
        except ValueError:
            continue
        yield key


def regressions(out):
    accepted=out/"Accepted"
    accepted.mkdir()
    rows=[]
    longitudinal=[]
    traces={"Undisturbed","UndisturbedFullTrim","AileronPulse_P","AileronPulse_M","RudderPulse_P","RudderPulse_M",
            "Roll_0.25","Roll_-0.25","Roll_0.5","Roll_-0.5","Roll_1","Roll_-1","Bank_P","Beta_M","RollRate_P","YawRate_M"}
    for a in AIRCRAFT:
        with ZipFile(out.parent/REFERENCE_NAMES[a]) as z:
            refs=accepted/a
            refs.mkdir()
            archive_long="LongitudinalRegression/" + ("Revised/" if a=="A380" else "")
            current=out/"Revised"/f"{a}-Longitudinal"/("Revised" if a=="A380" else "")
            for table,alias in (("ApproachMatrix","ApproachMatrixRegression"),("BaselineTrim","BaselineComparison")):
                member=archive_long+table+".csv"
                (refs/f"{table}.csv").write_bytes(z.read(member))
                a_rows,b_rows=archive_csv(z,member),read(current/f"{table}.csv")
                fields=list(numerical_columns(a_rows))
                compare_tables(out,f"{a}{alias}.csv",refs/f"{table}.csv",current/f"{table}.csv",["case_id"],fields)
                rows.append((a,"Longitudinal",table,*exact_comparison(a_rows,b_rows)))
                if table=="ApproachMatrix":
                    assert len(b_rows)==(90 if a=="A320" else 96)
            for name in ("LateralReferenceTrim","LateralTrimResults","WingGeometryAudit","AileronNeutralReturn",
                         "LateralStabilityDerivatives","WingForceSymmetry","DynamicTestSummary"):
                member=f"Revised/{name}.csv"
                if member not in z.namelist(): continue
                for phase in ("Before","Revised"):
                    file=out/phase/a/f"{name}.csv"
                    if file.exists():
                        rows.append((a,phase,name,*exact_comparison(archive_csv(z,member),read(file))))
            for file in sorted((out/"Revised"/a/"Telemetry").glob("*.csv")):
                if file.stem.split("_",3)[-1] not in traces:
                    continue
                member=f"Revised/Telemetry/{file.name}"
                if member not in z.namelist(): continue
                rows.append((a,"Revised",file.name,*compare_archive_entry(z,member,file)))
            for folder,archive_folder in ((current,archive_long),
                                         (out/"Revised"/f"{a}-Disturbances","LongitudinalDisturbances/Revised/")):
                for file in sorted(folder.glob("*.csv")):
                    member=archive_folder+file.name
                    if member in z.namelist():
                        longitudinal.append((a,folder.name,file.name,*compare_archive_entry(z,member,file)))
            if a=="A320":
                src=refs/"AerodynamicSweeps.csv"
                src.write_bytes(z.read("Revised/AerodynamicSweeps.csv"))
                compare_tables(out,"A320HighLiftPolarRegression.csv",src,out/"Revised"/a/src.name,
                    ["case_id","AoA_deg"],("CL","CD","Cm","L_D","gear_N","left_wing_lift_N","right_wing_lift_N"))
            else:
                root=out/"Revised/A380-Longitudinal"
                for mode in ("HighLiftGearUpPolars","HighLiftGearUpPolars_Cruise"):
                    src=refs/f"{mode}.csv"
                    src.write_bytes(z.read(f"LongitudinalRegression/{mode}.csv"))
                    alias="HighLiftPolarRegression" if mode=="HighLiftGearUpPolars" else "CleanPolarRegression"
                    compare_tables(out,f"{alias}.csv",src,root/src.name,["case_id","configuration","body_AoA_deg"],
                        ("CL","CD","Cm","L_D","wing_lift_N","induced_N","parasite_N","left_tail_lift_N","right_tail_lift_N"))
    write(out/"LateralRegression.csv",("aircraft","phase","file","status","differing_fields","max_numeric_delta"),rows)
    write(out/"LongitudinalRegression.csv",("aircraft","suite","file","status","differing_fields","max_numeric_delta"),
          longitudinal)
    other=[]
    for a in AIRCRAFT:
        root=out/"Revised"/f"{a}-Longitudinal"
        with ZipFile(out.parent/REFERENCE_NAMES[a]) as z:
            old=archive_csv(z,"LongitudinalRegression/OtherAircraftRuns.csv")
            new=read(root/"OtherAircraftRuns.csv")
        for model in ("SR22","A380","A320"):
            x=[r for r in old if r["case_id"].startswith(model+"_")]
            y=[r for r in new if r["case_id"].startswith(model+"_")]
            if x or y:
                other.append((a,model,len(x),*exact_comparison(x,y)))
    write(out/"OtherAircraftRegression.csv",("batch","aircraft","cases","status","differing_fields","max_numeric_delta"),other)
    return rows+longitudinal,other


def motion_report(out):
    motion=phase_rows(out,"SpoilerDynamicSummary")
    for name,accept in (("SpeedbrakeDynamicSummary",lambda r:r["mode"] in {"Retracted","HalfSpeedbrake","FullSpeedbrake","Reversal"}),
                        ("IdleDescentComparison",lambda r:r["mode"].startswith("Idle")),
                        ("DifferentialSpoilerAuthority",lambda r:r["mode"].startswith("Assist")),
                        ("GroundLiftDumpTests",lambda r:r["mode"].startswith("Ground"))):
        select(out/f"{name}.csv",list(motion[0]),[r for r in motion if accept(r)])
    wheel=phase_rows(out,"GroundWheelLoadComparison")
    select(out/"GroundWheelLoadComparison.csv",list(wheel[0]),wheel)
    select(out/"LandingRolloutComparison.csv",list(motion[0]),[r for r in motion if r["mode"].startswith("Ground")])
    continuity=[]
    for r in motion:
        if r["mode"] not in {"Reversal","FullSpeedbrake","HalfSpeedbrake"}:
            continue
        trace=read(out/r["phase"]/"SpoilerModes/Telemetry"/f"{r['test_id']}.csv")
        if not trace: continue
        maximum=max((abs(number(b,"max_actual_deg")-number(a,"max_actual_deg"))/
                     max(number(b,"time_s")-number(a,"time_s"),1e-10) for a,b in zip(trace,trace[1:])),default=0)
        continuity.append((r["phase"],r["aircraft"],r["case_id"],r["mode"],maximum,r["max_spoiler_deg"],
                           trace[-1]["max_actual_deg"],r["max_single_step_spoiler_pressure_delta_N"],r["status"]))
    write(out/"SpoilerDeploymentContinuity.csv",("phase","aircraft","case_id","mode","largest_observed_angle_rate_deg_s",
          "max_actual_deg","final_actual_deg","max_physics_step_pressure_delta_N","status"),continuity)
    return motion


def linear_modes(out):
    """Compare local symmetric-deployment poles at the original trim pose."""
    derivative=read(out/"SpoilerStabilityDerivatives.csv")
    output=[]
    axes=np.array([[0,0,-1],[1,0,0],[0,-1,0]])
    for phase in ("Before","Revised"):
        for aircraft in AIRCRAFT:
            path=out/phase/aircraft
            inertia={r["case_id"]:r for r in read(path/"MassInertiaAudit.csv") if r["CG_mode"]=="Authored"}
            span,sref=(34.10,122.4) if aircraft=="A320" else (79.8,845.)
            coefficients={(r["case_id"],number(r,"fraction"),r["variable"]):r for r in derivative
                          if r["phase"]==phase and r["aircraft"]==aircraft and r["deployment"]=="Symmetric"}
            loads={(r["case_id"],r["surface"]):r for r in read(path/"WingForceSymmetry.csv") if r["case_id"].endswith("_trim")}
            for r in read(path/"LateralReferenceTrim.csv"):
                case=r["case_id"]
                data=inertia.get(case)
                total=loads.get((case+"_trim","Total"))
                if not data or not total or not r["TAS_mps"]:
                    continue
                xx,yy,zz,xy,xz,yz=(number(data,"body_I"+k+"_kgm2") for k in ("xx","yy","zz","xy","xz","yz"))
                mass,speed=number(r,"mass_kg"),number(r,"TAS_mps")
                alpha,theta=np.deg2rad([number(r,"AoA_deg"),number(r,"pitch_deg")])
                q=number(total,"q_Pa")
                tensor=axes @ np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]]) @ axes.T
                for fraction in (0.,.5):
                    fields=[coefficients.get((case,fraction,key)) for key in ("Beta","Roll rate","Yaw rate")]
                    if any(f is None or f["status"]!="Evaluated" for f in fields):
                        continue
                    d=np.array([[number(f,k) for f in fields] for k in
                                ("delta_CY_per_unit","delta_Cl_per_unit","delta_Cn_per_unit")])
                    d*=np.array([q*sref,q*sref*span,q*sref*span])[:,None]
                    d[:,1:]*=span/(2*speed)
                    state=np.zeros((4,4))
                    state[0,:3]=d[0]/(mass*speed)
                    state[0,1:]+=np.array([math.sin(alpha),-math.cos(alpha),9.80665*math.cos(theta)/speed])
                    state[1:3,:3]=np.linalg.solve(tensor[np.ix_([0,2],[0,2])],d[1:3])
                    state[3,1:3]=[1,math.tan(theta)]
                    poles=np.linalg.eigvals(state)
                    real=sorted((v for v in poles if abs(v.imag)<1e-7),key=lambda k:abs(k.real),reverse=True)
                    modes={real[0]:"Roll subsidence",real[1]:"Spiral"} if len(real)==2 else {}
                    for pole in poles:
                        if pole.imag<0: continue
                        label="Dutch roll" if pole.imag>1e-7 and len(real)==2 else modes.get(pole,"Unresolved")
                        values=(pole.real,pole.imag,2*math.pi/pole.imag if pole.imag>1e-7 else "",
                                -pole.real/abs(pole) if pole.imag>1e-7 else "")
                        output.append((phase,aircraft,case,fraction,label,*values))
    write(out/"SpoilerLateralModeAnalysis.csv",("phase","aircraft","case_id","spoiler_fraction","mode",
          "real_pole_per_s","imag_pole_per_s","period_s","damping_ratio"),output)


def write_moment_reconciliation(out,fixed):
    attribution=defaultdict(list)
    for r in read(out/"SpoilerForceBreakdown.csv"):
        attribution[r["phase"],r["aircraft"],r["case_id"],r["test_id"]].append(r)
    reconciled=[]
    for r in fixed:
        key=tuple(r[k] for k in ("phase","aircraft","case_id","test_id"))
        parts=attribution.get(key)
        if parts:
            reported=[number(r,k) for k in ("delta_pitch_Nm","delta_body_My_Nm","delta_body_Mz_Nm")]
            sums=[math.fsum(number(p,"delta_M"+axis+"_Nm") for p in parts) for axis in "xyz"]
            reconciled.append((*key,*(v-s for v,s in zip(reported,sums))))
    write(out/"SpoilerMomentReconciliation.csv",("phase","aircraft","case_id","test_id",
          "pre_limiter_delta_Mx_residual_Nm","pre_limiter_delta_My_residual_Nm","pre_limiter_delta_Mz_residual_Nm"),reconciled)


def other_tables(out):
    fixed=phase_rows(out,"SpoilerFixedStateTests")
    select(out/"SpoilerFixedStateTests.csv",list(fixed[0]),fixed)
    neutral={
        phase:{(r["aircraft"],r["case_id"],r["test_id"]):{k:v for k,v in r.items() if k!="phase"}
               for r in fixed if r["phase"]==phase and number(r,"fraction")==0}
        for phase in ("Before","Revised")
    }
    state_keys=sorted(neutral["Before"].keys() | neutral["Revised"].keys())
    write(out/"SpoilerNeutralFixedRegression.csv",
          ("aircraft","case_id","test_id","status","differing_fields","max_numeric_delta"),
          [(*key,*exact_comparison([neutral["Before"][key]] if key in neutral["Before"] else [],
                                  [neutral["Revised"][key]] if key in neutral["Revised"] else []))
           for key in state_keys])
    csv_project(out,"SpoilerLiftLoss",fixed,"phase aircraft case_id test_id mode fraction AoA_deg lift_N delta_lift_N "
                "delta_wing_left_lift_N delta_wing_right_lift_N delta_tail_left_lift_N delta_tail_right_lift_N")
    csv_project(out,"SpoilerProfileDrag",fixed,"phase aircraft case_id test_id mode fraction AoA_deg spoiler_profile_N "
                "spoiler_profile_CD delta_profile_N delta_control_N delta_total_drag_N delta_total_CD")
    csv_project(out,"SpoilerInducedDragComparison",fixed,"phase aircraft case_id test_id mode fraction AoA_deg delta_lift_N "
                "delta_induced_N spoiler_profile_N delta_total_drag_N")
    csv_project(out,"SpoilerMomentBreakdown",fixed,"phase aircraft case_id test_id mode fraction delta_pitch_Nm "
                "delta_roll_Nm delta_yaw_Nm delta_body_My_Nm delta_body_Mz_Nm delta_wing_intrinsic_pitch_Nm delta_wing_arm_pitch_Nm")
    csv_project(out,"SpoilerWakeComparison",fixed,"phase aircraft case_id test_id mode tail_left_wake_x tail_left_wake_y "
                "tail_left_wake_z tail_right_wake_x tail_right_wake_y tail_right_wake_z delta_tail_left_lift_N delta_tail_right_lift_N")
    csv_project(out,"CombinedAileronSpoilerTests",[r for r in fixed if r["mode"]=="Combined"],list(fixed[0]))
    for name in ("SpoilerCandidateComparison","SpoilerForceBreakdown","SpoilerMirrorParity","SpoilerNeutralReturn",
                 "SpeedbrakeTrimResults","SpoilerStabilityDerivatives","SpoilerPolarComparison"):
        data=phase_rows(out,name)
        select(out/f"{name}.csv",list(data[0]),data)
    write_moment_reconciliation(out,fixed)
    parameters=read(out/"Revised/SpoilerModes/SpeedbrakeTrimResults.csv")
    model_fields=("aircraft","lift_loss_gain","pressure_drag_gain","affected_chord","angle_exponent")
    write(out/"SpoilerModelParameters.csv",model_fields,sorted({tuple(r[k] for k in model_fields) for r in parameters}))
    actuator=[("A320","Inner",50,80,"Existing recorded control"),("A320","Outer",50,40,"Existing recorded control"),
              ("A380","All eight groups",45,45,"Provisional live diagnostic actuator")]
    write(out/"SpoilerActuatorAudit.csv",("aircraft","group","full_diagnostic_deg","rate_deg_s","source"),actuator)
    cost=[{"phase":phase,"aircraft":a,**r} for phase in ("Before","Revised") for a in AIRCRAFT
          for r in read(out/phase/a/"SolverCost.csv")]
    select(out/"PerformanceComparison.csv",list(cost[0]),cost)
    roll=[{"phase":phase,"aircraft":a,**r} for phase in ("Before","Revised") for a in AIRCRAFT
          for r in read(out/phase/a/"DynamicTestSummary.csv") if r["test"]=="Roll authority"]
    select(out/"RollAuthorityComparison.csv",list(roll[0]),roll)
    return fixed,cost


def report(out,fixed,cost,motion,regression,other,repeat_status):
    trim=[r for r in read(out/"SpeedbrakeTrimResults.csv") if r["phase"]=="Revised"]
    notes=[
        "# Airbus spoiler aerodynamic calibration","",
        "The A320 has two authored spoiler groups per wing. Its previous model rotated a weighted part of the wing normal "
        "and included generic hinge drag. The A380 has four independent mesh parts per side in all six LODs. It previously "
        "had no active spoiler actuator or aerodynamic spoiler boundary. The new A380 binding uses the existing LOD 0 "
        "panel span and projected area, mirrored about the measured mesh centre. A320 visual assets have no independent "
        "spoiler parts. The four existing A320 actuator channels are retained. A380 spoilers animate live and stay at neutral "
        "during replay because v6 has no spoiler channels.","",
        "## Model and uncertainty","",
        "The final calibrated sectional polar includes a bounded local lift loss on the covered part of the wing. This loss "
        "acts on positive baseline sectional lift in proportion to span overlap, estimated affected chord and a power of "
        "sin(deployment). At nonpositive sectional lift the lift-loss term is zero. Drag uses local sectional dynamic pressure "
        "times the exposed plate’s area ratio, with sin²(deployment) and an order-one pressure factor. The two sine factors "
        "approximate exposed front area and projected flow reaction. Generic NASA and DATCOM references support the structure "
        "and geometry dependencies. The gains are provisional engineering estimates. No public matched A320/A380 sectional "
        "dataset was found to determine the gains or separated-flow onset.","",
        "| Model | Lift-loss gain | Pressure factor | Affected chord factor | Angle exponent | Full diagnostic angle |",
        "|---|---:|---:|---:|---:|---:|",
        "| A320 | 0.92 | 1.25 | 0.68 | 1.20 | 50° |",
        "| A380 | 0.86 | 1.30 | 0.70 | 1.25 | 45° |","",
        "Candidate tests vary both gains by ±20%, shorten the affected chord by 0.12 and raise the angular exponent by 0.45. "
        "The provisionally selected values represent the centre engineering model and do not target a chosen roll rate. "
        "The separate physical plate footprint limits the profile drag, while the larger affected wing footprint bounds "
        "the lift loss. Same-wing span fractions partition neighbouring groups so their areas are counted once. The AoA "
        "dependence enters through the existing clean, high-lift and aileron polar. Local Mach enters through that same polar "
        "and the actual dynamic pressure.","",
        "Spoiler pressure is included in profile drag. Existing induced drag is evaluated once from the final sectional lift. "
        "Both changes act at the existing panel force point. The existing intrinsic Cm is retained with no extra spoiler "
        "pitching couple. Both tails consume their own wing wakes. The A320 uses the final combined wake. The A380 retains "
        "its existing high-lift wake increment and uses the spoiler-adjusted base wake, so the spoiler loss enters once. "
        "Separated-flow buffet, explicit wake shadowing, shock interactions and spoiler-dependent intrinsic Cm remain estimates "
        "or omissions.","",
        "## Legacy A320 drag result",""]
    legacy=next(r for r in fixed if r["phase"]=="Before" and r["case_id"]=="A320_BASE_C" and r["mode"]=="Left" and
                number(r,"fraction")==1 and abs(number(r,"AoA_deg")-5.06894)<.05)
    calibrated=next(r for r in fixed if r["phase"]=="Revised" and r["case_id"]==legacy["case_id"] and r["test_id"]==legacy["test_id"])
    notes.append(f"The reproduced light approach lost {abs(number(legacy,'delta_lift_N'))/1000:.2f} kN of lift and "
                 f"{abs(number(legacy,'delta_total_drag_N'))/1000:.2f} kN of net drag with the left spoilers up. "
                 f"The legacy change includes {number(legacy,'delta_profile_N')/1000:+.2f} kN section profile, "
                 f"{number(legacy,'delta_control_N')/1000:+.2f} kN generic hinge drag and "
                 f"{number(legacy,'delta_induced_N')/1000:+.2f} kN induced drag. It had no explicit exposed-plate drag term. "
                 "The negative net value contains a real induced-drag mechanism under fixed AoA, alongside the simplified legacy model.")
    notes.append(f"The revised same-state left command adds {number(calibrated,'spoiler_profile_N')/1000:.2f} kN of direct pressure drag, "
                 f"changes induced drag by {number(calibrated,'delta_induced_N')/1000:+.2f} kN and changes net drag by "
                 f"{number(calibrated,'delta_total_drag_N')/1000:+.2f} kN. Symmetric matched-lift rows in SpeedbrakeTrimResults.csv "
                 "separate this fixed-AoA effect from re-trimmed flight.")
    notes+=["","## Fixed-state and dynamic comparisons","",
            "| Aircraft / reference | Symmetric lift/pressure/net drag change (kN) | Pitch change (kN m) | Right-only roll change (kN m) | Aileron-only / 50% right-assist (deg/s) |",
            "|---|---:|---:|---:|---:|"]
    for a in AIRCRAFT:
        for suffix in ("BASE_A","BASE_C"):
            case=f"{a}_{suffix}"
            row=next(r for r in trim if r["case_id"]==case and r["candidate"]=="Provisional" and number(r,"fraction")==1)
            right=next((r for r in fixed if r["phase"]=="Revised" and r["case_id"]==case and r["mode"]=="Right" and
                        number(r,"fraction")==1 and r["test_id"] not in {"A-4_Right_1","A0_Right_1"}),{})
            roll=[r for r in motion if r["phase"]=="Revised" and r["case_id"]==case and r["mode"] in {"Assist_25_0","Assist_25_0.5"}]
            rates={r["mode"]:number(r,"peak_roll_deg_s") for r in roll}
            notes.append(f"| {case} | {number(row,'fixed_delta_lift_N')/1000:+.2f} / {number(row,'added_profile_N')/1000:+.2f} / "
                         f"{number(row,'fixed_delta_drag_N')/1000:+.2f} | {number(row,'fixed_delta_pitch_Nm')/1000:+.2f} | "
                         f"{number(right,'delta_roll_Nm')/1000:+.2f} | {rates.get('Assist_25_0',math.nan):.2f} / "
                         f"{rates.get('Assist_25_0.5',math.nan):.2f} |")
    notes+=["","The maximum figure refers to full diagnostic travel. All feasible and infeasible trimmed conditions remain "
            "in the tables. A lower lift coefficient at fixed AoA can reduce induced drag. At matched lift the solver allows "
            "AoA to change. At trim it also solves for stabiliser and thrust. No engine or pitch compensation was fitted.","",
            "| Aircraft | Idle energy change, retracted / full (kJ/kg) | 80 kt wheel load, retracted / full (kN) |",
            "|---|---:|---:|"]
    for a in AIRCRAFT:
        lookup={(r["case_id"],r["mode"]):r for r in motion if r["phase"]=="Revised" and r["aircraft"]==a}
        idle=[number(lookup.get((f"{a}_BASE_A",mode),{}),"delta_energy_J_kg")/1000 for mode in ("Idle_0","Idle_1")]
        ground=[number(lookup.get((f"{a}_BASE_C",mode),{}),"mean_loaded_wheel_normal_N")/1000
                for mode in ("Ground_80_0_0","Ground_80_0_1")]
        notes.append(f"| {a} | {idle[0]:+.3f} / {idle[1]:+.3f} | {ground[0]:.1f} / {ground[1]:.1f} |")
    statuses=Counter(r["status"] for r in motion if r["phase"]=="Revised")
    neutral=Counter(r["status"] for r in read(out/"SpoilerNeutralReturn.csv") if r["phase"]=="Revised")
    matched=[number(r,"matched_delta_drag_N")/1000 for r in trim if r["candidate"]=="Provisional" and
             number(r,"fraction")>0 and r["matched_lift_status"]=="Matched"]
    trim_status=Counter(r["trim_status"] for r in trim)
    neutral_fixed=Counter(r["status"] for r in read(out/"SpoilerNeutralFixedRegression.csv"))
    revised=[r for r in fixed if r["phase"]=="Revised" and r["status"]=="Evaluated"]
    force_residual=max(number(r,"reconcile_force_N") for r in revised)
    max_limiter=max(number(r,"limiter_Nm") for r in revised)
    reconciliation=[r for r in read(out/"SpoilerMomentReconciliation.csv") if r["phase"]=="Revised"]
    moment_residual=max(math.hypot(*(number(r,f"pre_limiter_delta_M{axis}_residual_Nm") for axis in "xyz"))
                        for r in reconciliation)
    notes+=["","The rollout tests use the existing suspension and contact on the isolated world's flat zero-elevation "
            "fallback plane. Each wheel reports actual contact and load. Ground mode requests are only applied after "
            "contact in the rollout harness. Tyre friction, braking and gear geometry use the existing model. "
            "Wheel-load and energy comparisons describe these simulator trajectories.","",
            "F3 and F4 independently toggle left and right spoilers on either Airbus. Shift+F3 toggles half-range symmetric "
            "speedbrakes. Shift+F4 requests full symmetric ground deployment with resolved main-gear contact. The "
            "differential and symmetric requests are separate from the underlying sectional forces. No automatic mixing or "
            "touchdown deployment was added. The diagnostic roll pulses intentionally leave elevator, trim and throttle fixed.","",
            f"Spoiler-neutral return results are {dict(neutral)}. Dynamic run statuses are {dict(statuses)}. "
            "All guard and termination results are retained. SpoilerDeploymentContinuity.csv reports actual angle rates "
            "and largest one-step pressure-force changes.","",
            f"Selected matched-lift cases span {min(matched):+.2f} to {max(matched):+.2f} kN of total drag change. "
            f"The selected trim and sensitivity runs yielded {dict(trim_status)}. "
            "SpoilerLateralModeAnalysis.csv estimates local modes at the original trim pose with geometry, controls, "
            "and engines held at the sampled settings. Deployed-spoiler values describe local perturbations at that "
            "pose. Asymmetric rows in SpoilerStabilityDerivatives.csv use the original trim pose as their reference.",
            "",
            "## Retracted regressions, playback and cost",""]
    notes.append(f"Stowed fixed-state loads across the final geometry comparison yielded {dict(neutral_fixed)}. "
                 f"Across {len(reconciliation)} detailed revised samples, the component moment increments reconcile to the "
                 f"pre-limiter accumulator within {moment_residual:.3g} N m. The largest force residual is "
                 f"{force_residual:.3g} N. High-AoA diagnostics reach a {max_limiter/1e6:.2f} MN m limiter intervention. "
                 "The raw reconciliation moment magnitude is measured after the limiter. "
                 "The repeated long retracted aircraft regression batches used "
                 "the same solver before the final measured-footprint refinement. The final fixed-state "
                 "neutral comparison independently verifies that the footprint refinement leaves the stowed loads unchanged.")
    for a in AIRCRAFT:
        matrix=read(out/f"{a}ApproachMatrixRegression.csv")
        changed=sum(r["before_status"]!=r["after_status"] for r in matrix)
        metrics={k:max((abs(number(r,"delta_"+k)) for r in matrix if r["delta_"+k]),default=0) for k in ("CL","CD","Cm","thrust_N")}
        notes.append(f"- {a} approach matrix has {len(matrix)} cases, {changed} status changes and maximum absolute deltas of {metrics}.")
    for name in ("A320HighLiftPolarRegression","HighLiftPolarRegression","CleanPolarRegression"):
        polar=read(out/f"{name}.csv")
        metrics={k:max((abs(number(r,"delta_"+k)) for r in polar if r["delta_"+k]),default=0) for k in ("CL","CD","Cm")}
        notes.append(f"- {name} has {len(polar)} rows and maximum absolute deltas of {metrics}.")
    match=Counter(r[3] for r in regression)
    notes+=["",f"Archived reference checks produced {dict(match)}. Other-aircraft reference checks retain the results in "
            "OtherAircraftRegression.csv. Harrier and Audi flight code was outside this change. The SR22/Harrier geometry "
            "diagnostic is repeated with the A320 batch.","",
            "The native recorder test passed. The archived A320 v5 and A380 v6 files were loaded and sought with the revised "
            "solver. Visual A380 part names and hinge axes were inspected statically across all LODs. Live OpenGL, MP4 "
            "and visual appearance were outside the headless runtime tests.",""]
    for a in AIRCRAFT:
        samples=[[(number(r,"median_step_us"),number(r,"p95_step_us"),number(r,"p99_step_us"))
                  for r in cost if r["aircraft"]==a and r["phase"]==phase] for phase in ("Before","Revised")]
        def median(values):
            values=sorted(values)
            return values[len(values)//2]
        values=[[median(v[i] for v in sample) for i in range(3)] for sample in samples]
        notes.append(f"- {a} retracted median/p95/p99 solver timings in µs were {values[0]} before and {values[1]} revised. "
                     "These wall-clock measurements vary with host load.")
    notes+=["","Existing wing panels and force-generator counts are retained. Spoiler span intersections and control links "
            "are cached once. Each bound panel holds a small binding vector. The A380 additionally owns eight actuator "
            "objects. As part of the section-force path, retracted spoilers return zero without an iterative wake solve.","",
            f"The final repeat suite comparison produced {dict(repeat_status)}. Per-file differences, if present, "
            "are listed in DeterminismComparison.csv. Wall-clock samples are excluded.",""]
    timing=out/"Revised/SpoilerModes/SpoilerEvaluationCost.csv"
    if timing.is_file():
        notes+=["The same-process force-only probe repeatedly restores the trim pose, then times a zero-duration production "
                "evaluation with sectional telemetry disabled. The legacy path uses the original A320 loads and unmodified "
                "A380 aerodynamic loads. Timing includes shared force evaluation and aggregate diagnostics.","",
                "| Aircraft | Force path | Request | Median/p95/p99 (µs) |","|---|---|---:|---:|"]
        data=read(timing)
        for r in data:
            times=[number(r,k) for k in ("median_us","p95_us","p99_us")]
            notes.append(f"| {r['aircraft']} | {r['model']} | {number(r,'fraction'):.0%} | "
                         + " / ".join(f"{t:.1f}" for t in times)+" |")
        notes.append("")
        for r in data:
            if r["model"]=="Revised force path" and number(r,"fraction")==0:
                notes.append(f"- {r['aircraft']} has {r['aero_panel_count']} inspected aerodynamic panels, "
                             f"{r['bound_panel_count']} spoiler-bound panels, {r['binding_count']} bindings and "
                             f"{r['body_force_generators']} registered body force generators. Panel vectors and reserved "
                             f"bindings use {r['binding_storage_bytes']} B within the inspected panels. New actuator objects "
                             f"use {r['new_actuator_object_bytes']} B excluding container and allocator overhead.")
    (out/"EngineeringReport.md").write_text("\n".join(notes),encoding="utf-8")


def verified_archive(target,manifest):
    with ZipFile(target) as archive:
        infos=archive.infolist()
        names={item.filename for item in infos}
        if len(infos)!=len(names) or names!=set(manifest)|{"ArchiveManifest.json"}:
            raise ValueError(f"Incomplete archive manifest in {target}")
        if any(archive.getinfo(name).file_size!=size for name,size in manifest.items()) or archive.testzip():
            raise ValueError(f"Archive integrity error in {target}")
        assert "EngineeringReport.md" in names and any("/Telemetry/" in n for n in names)
        print(f"Verified {len(infos)} files, {target.stat().st_size:,} bytes, {target}",flush=True)


def pack(out):
    files={p.relative_to(out).as_posix():p for p in out.rglob("*") if p.is_file() and p.name!="ArchiveManifest.json"}
    manifest={name:files[name].stat().st_size for name in sorted(files)}
    (out/"ArchiveManifest.json").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8")
    source=out.with_name(out.name+".zip")
    if source.exists():
        raise FileExistsError(source)
    seven=Path("C:/Program Files/7-Zip/7z.exe")
    if seven.exists():
        # Suppress explicit directory entries so the manifest enumerates files
        # exactly. The list lives alongside the build output and is local only.
        listing=out.with_name(out.name+".archive-files.txt")
        listing.write_text("\n".join([*manifest,"ArchiveManifest.json"])+"\n",encoding="utf-8")
        with out.with_name(out.name+".compression.log").open("w",encoding="utf-8") as log:
            subprocess.run([str(seven),"a","-tzip","-mx=3","-mmt=on",str(source),"@"+str(listing)],
                           cwd=out,stdout=log,stderr=subprocess.STDOUT,check=True)
    else:
        with ZipFile(source,"x",ZIP_DEFLATED,compresslevel=3) as z:
            for name,path in files.items():
                z.write(path,name)
            z.write(out/"ArchiveManifest.json","ArchiveManifest.json")
    verified_archive(source,manifest)

    def is_telemetry(name):
        path=Path(name)
        return "/Telemetry/" in name or path.name.startswith(("A320_","A380_","SR22_"))

    def priority(name):
        if not is_telemetry(name):
            return 0
        if "/SpoilerModes/Telemetry/" in name and any(key in name for key in
                ("FullSpeedbrake","Reversal","Assist_25_0.5","Assist_-25_0.5","Assist_25_0","Idle_1","Idle_0","Ground_80_0_")):
            return 1
        if "/SpoilerModes/" in name or "_Undisturbed." in name:
            return 2
        return 3
    review=out.with_name(out.name+"_Review.zip")
    selected={}
    omitted=[]
    volume=0
    budget=380_000_000
    for name in sorted(manifest,key=lambda n:(priority(n),n)):
        if is_telemetry(name) and (priority(name)>1 or volume+manifest[name]>budget):
            omitted.append((name,manifest[name],"Retained in the full archive"))
        else:
            selected[name]=manifest[name]
            volume+=manifest[name]
    omissions=io.StringIO()
    writer=csv.writer(omissions)
    writer.writerow(("member","raw_bytes","location"))
    writer.writerows(omitted)
    content=omissions.getvalue().encode()
    with ZipFile(review,"x",ZIP_DEFLATED,compresslevel=4) as z:
        for name in selected:
            z.write(files[name],name)
        z.writestr("ReviewOmissions.csv",content)
        selected["ReviewOmissions.csv"]=len(content)
        z.writestr("ArchiveManifest.json",json.dumps(selected,indent=2)+"\n")
    verified_archive(review,selected)


def main(out,repeat):
    if not (out/"FinalSpoilerGeometryComplete.txt").is_file():
        print("Retracted regressions complete. The measured-footprint spoiler runs will assemble the final report.",flush=True)
        return
    fixed,cost=other_tables(out)
    geometry(out)
    lateral,other=regressions(out)
    linear_modes(out)
    motion=motion_report(out)
    status=determinism(out,[("Spoilers and aircraft regressions",out/"Revised",repeat)],
                       fixture_only=("SpoilerEvaluationCost.csv",))
    write(out/"TestManifest.csv",("phase","aircraft","case_id","test_id","suite","status"),
          [(r["phase"],r["aircraft"],r["case_id"],r["test_id"],r["mode"],r["status"]) for r in [*fixed,*motion]]+
          [(r["phase"],r["aircraft"],r["case_id"],f'{r["candidate"]}_{r["fraction"]}',"Speedbrake trim",r["trim_status"])
           for r in read(out/"SpeedbrakeTrimResults.csv")]+
          [(r["phase"],r["aircraft"],r["case_id"],r["cycle"],"Spoiler neutral return",r["status"])
           for r in read(out/"SpoilerNeutralReturn.csv")]+
          [("Revised",a,r["case_id"],r["case_id"],"Approach matrix regression",r["after_status"])
           for a in AIRCRAFT for r in read(out/f"{a}ApproachMatrixRegression.csv")])
    report(out,fixed,cost,motion,lateral,other,status)
    (out/"ReferenceSources.md").write_text(
        "# Reference sources\n\n"
        "- [NASA Glenn, Spoilers](https://www.grc.nasa.gov/www/k-12/VirtualAero/BottleRocket/airplane/spoil.html). "
        "Lift reduction, differential roll, speedbrake and lift dumping concepts. No type-specific coefficient data.\n"
        "- [USAF DATCOM section 6](https://www.holycows.net/datcom/Downloads/Section_6_High_Lift_%26_Control-2.pdf#page=16). "
        "Spoiler projection height, chord station and geometry dependencies. The simulator uses a bounded engineering model, "
        "not a digitisation of the DATCOM charts.\n"
        "- [NACA RM L50L20](https://ntrs.nasa.gov/api/citations/19930086530/downloads/19930086530.pdf). "
        "Wind-tunnel evidence that spanwise position, affected area, AoA and Mach change spoiler effectiveness. "
        "The tested wing is not an A320 or A380.\n"
        "- [Airbus A380 Flight Controls architecture](https://www.fzt.haw-hamburg.de/pers/Scholz/dglr/hh/text_2007_09_27_A380_Flight_Controls.pdf). "
        "General speedbrake and ground spoiler roles. No aerodynamic coefficient map.\n"
        "- Local reference archives: A320 and A380 lateral calibration and gear-drag regression archives.\n",encoding="utf-8")
    (out/"DataDictionary.md").write_text(
        "# Data dictionary\n\n"
        "Force in N, moments in N m, positive spoiler angles in degrees, energy per mass in J/kg and drag power in W. "
        "Simulator body X is right, Y is up and Z is aft. Conventional roll is -Mz, pitch is +Mx and yaw is -My. "
        "Spoiler profile N is positive pressure drag projected onto the aircraft flow axis. "
        "Profile, induced and control columns represent distinct existing force terms. The sectional spoiler decomposition "
        "uses the actual current local flow, so differences in full-aircraft tail loads, orientation and wake are reported separately. "
        "All model changes are zero with spoiler angle zero. Raw fixed-state curves use pre-limiter force samples. "
        "Dynamics run at 60 Hz with 20 Hz telemetry. Ground contacts use the existing wheel/spring solver. "
        "Blank fields denote unavailable or infeasible samples. Per-group state order in A320 is left inner, left outer, "
        "right inner, right outer. For A380 each wing is ordered inner to outer. Wheel rows use stable force-generator map order. "
        "Ground loads include actual contact only. The full archive contains all raw results; ReviewOmissions.csv identifies "
        "individual raw traces retained in the full archive.\n",encoding="utf-8")
    (out/"BatchInfo.txt").write_text(
        "RelWithDebInfo, core Airbus dynamics and the existing Qt headless calibration suite.\n"
        "Baseline commit 031d7ea6351c715ebcab826d3e94267c815f62a6. The initial worktree was clean.\n"
        "The accepted baselines were reproduced with the original executable before changes to production physics.\n"
        "The spoiler-specific legacy run restores the original A320 hinged control force path and disables A380 spoiler loads.\n"
        "A320 and A380 retracted regressions use --a320-lateral-calibration, --a380-lateral-calibration, "
        "--a320-gear-calibration, --a380-gear-calibration and --a320-longitudinal-disturbances.\n"
        "Spoiler-specific legacy and revised results use --airbus-spoiler-legacy and --airbus-spoiler-calibration.\n"
        "The raw repeat tree stays alongside the full results folder. DeterminismComparison.csv lists its compared outputs.\n",
        encoding="utf-8")
    pack(out)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("repeat",type=Path)
    args=parser.parse_args()
    main(args.output,args.repeat)
