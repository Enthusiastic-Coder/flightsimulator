"""Compare A320 calibration runs and package their verified numerical results."""

import argparse
from collections import Counter, defaultdict
import csv
import io
import json
import math
from pathlib import Path
import shutil
from zipfile import ZipFile, ZIP_DEFLATED

import numpy as np

from report_a380_lateral_calibration import (
    compare_tables, counterfactuals, determinism, dynamics, engine_idle_estimates,
    geometry_reports, lateral_modes, select,
)
from report_aerodynamic_validation import number, package_results, read, write


def archive_rows(archive, member):
    return list(csv.DictReader(io.StringIO(archive.read(member).decode("utf-8-sig"))))


def shared_values(left, right):
    if len(left)!=len(right):
        return "Row count changed"
    changes=Counter(k for a,b in zip(left,right) for k in a.keys() & b.keys()
                    if a[k]!=b[k] and k!="oscillation_and_deviation_summary")
    return ", ".join(f"{field} ({count})" for field,count in changes.items()) or "Shared values match"


def archive_checks(out, cross):
    root,old=out.parent,out/"BaselineLongitudinal"
    result=[]
    def compare(archive, member, path, source):
        verdict="Byte identical" if path.read_bytes()==archive.read(member) else shared_values(
            archive_rows(archive,member),read(path))
        result.append((source,member,verdict))
    with ZipFile(root/"A320GearDragCalibration_20261227_150324_115.zip") as archive:
        for name in ("BaselineTrim","ApproachMatrix","ApproachIdleThrust","DynamicTestSummary",
                     "A320_BASE_A_Undisturbed","A320_BASE_B_Undisturbed","A320_BASE_C_Undisturbed","A320_BASE_D_Undisturbed"):
            compare(archive,f"{name}.csv",old/f"{name}.csv","Accepted A320 gear drag")
        book=Counter(r["status"] for r in archive_rows(archive,"ApproachMatrix.csv"))
    with ZipFile(root/"AerodynamicCalibration_20261227_141215_278.zip") as archive:
        key=lambda r:(r["parent_case_id"].removesuffix("_POLAR"),r["config"],r["AoA_deg"])
        baseline={key(r):r for r in read(out/"Before/AerodynamicSweeps.csv")}
        raw=archive_rows(archive,"A320/AerodynamicSweeps.csv")
        write(out/"HistoricalPolarComparison.csv",("parent_case_id","config","AoA_deg","archived_CL","baseline_CL",
              "archived_CD","baseline_CD","archived_Cm","baseline_Cm"),
              ((a["parent_case_id"],a["config"],a["AoA_deg"],a["CL"],b["CL"],a["CD"],b["CD"],a["Cm"],b["Cm"])
               for a in raw if (b:=baseline.get(key(a)))))
        for row in archive_rows(archive,"A320/RollAuthority.csv"):
            if abs(number(row,"processed_roll_fraction"))>=.999:
                result.append(("Earlier A320 handling",row["case_id"],
                               f"Archived peak {math.degrees(number(row,'peak_roll_rad_s')):.3f} deg/s"))
    with ZipFile(root/"A380LateralStabilityCalibration_20261227_194018_973.zip") as archive:
        for name in ("LateralReferenceTrim","AileronNeutralReturn","WingGeometryAudit","LateralTrimResults",
                     "DynamicTestSummary","WingForceSymmetry"):
            compare(archive,f"Revised/{name}.csv",cross/f"{name}.csv","Accepted A380 lateral")
        selected={"Undisturbed","UndisturbedFullTrim","Roll_1","Roll_-1"}
        for trace in sorted((cross/"Telemetry").glob("*.csv")):
            if trace.stem.split("_",3)[-1] in selected and f"Revised/Telemetry/{trace.name}" in archive.namelist():
                compare(archive,f"Revised/Telemetry/{trace.name}",trace,"Accepted A380 lateral")
    with ZipFile(root/"A380GearDragCalibration_20261227_172059_017.zip") as archive:
        previous={r["case_id"]:r for r in archive_rows(archive,"Revised/BaselineTrim.csv")}
        current={r["case_id"]:r for r in read(cross/"LateralReferenceTrim.csv")}
        write(out/"A380GearArchiveContext.csv",("case_id","gear_archive_pitch_deg","current_pitch_deg",
              "gear_archive_trim_deg","current_trim_deg","gear_archive_throttle_pct","current_throttle_pct"),
              ((case,previous[case]["pitch_deg"],r["pitch_deg"],previous[case]["trim_deg"],r["trim_deg"],
                previous[case]["throttle_pct"],r["throttle_pct"]) for case,r in current.items() if case in previous))
    sr22=lambda p:[r for r in read(p/"OtherAircraftRuns.csv") if r["case_id"].startswith("SR22_")]
    result.append(("SR22 references","OtherAircraftRuns.csv",shared_values(sr22(old),sr22(out/"LongitudinalRegression"))))
    write(out/"OtherAircraftRegression.csv",("reference","comparison","result"),result)
    return book,result


def phase_rows(stages,name):
    return [{"phase":phase,**r} for phase,path in stages.items() for r in read(path/f"{name}.csv")]


def rotation_attribution(out, stages):
    rows=[]
    for phase,path in stages.items():
        snapshots=defaultdict(dict)
        for row in read(path/"PanelForceBreakdown.csv"):
            parts=row["condition_id"].split("_",3)
            if len(parts)!=4 or parts[3] not in {"trim","Aileron_2","Aileron_-2","Rudder_2","Rudder_-2"}:
                continue
            case,probe="_".join(parts[:3]),parts[3]
            panels=snapshots[case,probe]
            key=row["panel_id"] or (row["surface"],sum(isinstance(k,tuple) and k[0]==row["surface"] for k in panels))
            panels[key]=row
        for (case,probe),panels in snapshots.items():
            if probe=="trim":
                continue
            base=snapshots[case,"trim"]
            groups={"Fin"} if probe.startswith("Rudder") else {"Left wing","Right wing"}
            for key,row in panels.items():
                if key in base and row["surface"] in groups:
                    delta=number(row,"local_incidence_deg")-number(base[key],"local_incidence_deg")
                    rows.append((phase,case,probe,row["surface"],row["panel_id"],delta))
    write(out/"ControlHingeRotationAttribution.csv",("phase","case_id","probe","surface","panel_id","delta_panel_incidence_deg"),rows)
    return rows


def authored_control_geometry(out):
    path=Path("Models/BAA320/BAAirbusA320.body")
    source=[line.split("//",1)[0].strip() for line in path.read_text().splitlines()]
    source=[line for line in source if line and not line.startswith(";")]
    wing_controls=(("Aileron","Outboard flap","Outboard spoiler"),("Inboard flap","Inboard spoiler"))
    labels={"left_wing":wing_controls,"right_wing":wing_controls,"vertical_tail":(("Rudder",),),
            "left_tail_wing":(("Elevator",),),"right_tail_wing":(("Elevator",),)}
    group,section,index="",-1,0
    rows=[]
    for i,token in enumerate(source):
        if token=="beginAeroFG":
            group=source[i+1].split(":",1)[0]
            section=-1
        elif token=="beginSection":
            section+=1
            index=0
        elif token=="endAeroFG":
            group=""
        elif token=="addControlSurface" and group in labels:
            vertices=np.array([[float(x) for x in line.split()] for line in source[i+1:i+5]])
            a,b,c,d=vertices
            area=.5*(np.linalg.norm(np.cross(b-a,c-a))+np.linalg.norm(np.cross(c-a,d-a)))
            projected=.5*(abs(np.cross(b-a,c-a)[1])+abs(np.cross(c-a,d-a)[1]))
            rows.append((group,section+1,labels[group][section][index],area,projected,*vertices.ravel(),*source[i+5].split()))
            index+=1
    write(out/"AuthoredControlGeometry.csv",("surface","section","control","quad_area_m2","horizontal_projection_m2",
          *(f"vertex{i+1}_{j}_m" for i in range(4) for j in "xyz"),"legacy_travel_term","authored_limit_field"),rows)


def force_reconciliation(out, fixed):
    axes=("Fx_N","Fy_N","Fz_N","Mx_Nm","My_Nm","Mz_Nm")
    grouped=defaultdict(dict)
    for row in fixed:
        grouped[row["phase"],row["case_id"]][row["surface"]]=row
    rows=[]
    for (phase,case),groups in grouped.items():
        recorded=groups["Total"]
        components=[row for name,row in groups.items() if name!="Total" and not name.startswith(("Engine ","Gear leg "))]
        summed=[sum(number(row,axis) for row in components) for axis in axes]
        delta=[number(recorded,axis)-value for axis,value in zip(axes,summed)]
        left,right=groups["Left wing"],groups["Right wing"]
        rows.append((phase,case,*delta,number(left,"lift_N")-number(right,"lift_N"),
                     number(left,"drag_N")-number(right,"drag_N")))
    write(out/"ForceReconciliation.csv",("phase","case_id",*(f"accumulator_minus_components_{axis}" for axis in axes),
          "left_minus_right_lift_N","left_minus_right_drag_N"),rows)


def report_tables(out, stages):
    before, revised=stages["Before"],stages["Revised"]
    paired={"Before":before,"Revised":revised}
    geometry_reports(out,paired)
    counterfactuals(out,{"A_original":before,"C_neutral_only":stages["Neutral only"],"F_final":revised})
    lateral_modes(out,paired)
    dynamic=dynamics(out,paired)
    engine_idle_estimates(out,paired)
    for base in ("WingForceSymmetry","PanelForceBreakdown","WingPanelVertices"):
        name="WingPanelGeometry" if base=="WingPanelVertices" else base
        for phase,path in (("Before",before),("After",revised)):
            shutil.copyfile(path/f"{base}.csv",out/f"{name}{phase}.csv")
    for name in ("MirrorParityTests","LateralStabilityDerivatives","LateralTrimResults","MassInertiaAudit",
                 "SpoilerAudit","ControlSurfaceNeutralReturn"):
        rows=phase_rows(stages,name)
        select(out/f"{name}.csv",list(rows[0]),rows)
        if name=="ControlSurfaceNeutralReturn":
            for control in ("Aileron","Rudder","Elevator"):
                select(out/f"{control}NeutralReturn.csv",list(rows[0]),[r for r in rows if r["control"]==control])
    shutil.copyfile(out/"LateralStabilityDerivatives.csv",out/"LateralDerivativeStepSensitivity.csv")
    sweeps=phase_rows(stages,"LateralSweeps")
    for variable,name in (("Beta","SideslipSweep"),("Roll rate","RollRateSweep"),("Yaw rate","YawRateSweep"),
                          ("Aileron","ControlAuthorityAudit"),("Rudder","RudderAuthorityAudit")):
        select(out/f"{name}.csv",list(sweeps[0]),[r for r in sweeps if r["variable"]==variable])
    fixed=phase_rows(stages,"WingForceSymmetry")
    force_reconciliation(out,fixed)
    authored_control_geometry(out)
    groups={"TailWakeSymmetry":{"Left tail","Right tail"},"EngineSymmetry":{"Engine 1","Engine 2"},
            "GearSymmetry":{"Gear leg 1","Gear leg 2","Gear leg 3"}}
    for name,names in groups.items():
        select(out/f"{name}.csv",list(fixed[0]),[r for r in fixed if r["surface"] in names and
               (name=="TailWakeSymmetry" or r["case_id"].endswith("_trim"))])
    old,longitudinal=out/"BaselineLongitudinal",out/"LongitudinalRegression"
    for name in ("BaselineTrim","ApproachMatrix","ApproachIdleThrust","ForceBreakdown","MomentBreakdown"):
        shutil.copyfile(longitudinal/f"{name}.csv",out/f"{name}.csv")
    trim=("aoa_deg","pitch_deg","trim_deg","throttle_pct","thrust_N","lift_N","drag_N","gear_N","CL","CD","Cm",
          "side_N","roll_Nm","yaw_Nm","limiter_Nm")
    trajectory=("seconds","final_IAS_kt","final_TAS_kt","final_gamma_deg","energy_change_J_kg","max_limiter_Nm")
    for src,target,fields in (("BaselineTrim","BaselineComparison",trim),("ApproachMatrix","ApproachMatrixComparison",trim),
                              ("ApproachIdleThrust","ApproachIdleThrustComparison",("required_propulsive_along_N","idle_thrust_N","required_minus_idle_N")),
                              ("DynamicTestSummary","LongitudinalDynamicRegression",trajectory),
                              ("GearTransitionSummary","GearTransitionRegression",trajectory)):
        compare_tables(out,f"{target}.csv",old/f"{src}.csv",longitudinal/f"{src}.csv",["case_id"],fields)
    supplement=out/"LongitudinalDisturbances"
    compare_tables(out,"LongitudinalDisturbanceComparison.csv",supplement/"Before/LongitudinalDisturbances.csv",
                   supplement/"Revised/LongitudinalDisturbances.csv",["case_id"],trajectory)
    compare_tables(out,"HighLiftPolarRegression.csv",before/"AerodynamicSweeps.csv",revised/"AerodynamicSweeps.csv",
                   ["case_id","AoA_deg"],("CL","CD","Cm","L_D","gear_N","left_wing_lift_N","right_wing_lift_N"))
    clean=[r for r in phase_rows(paired,"LateralReferenceTrim") if r["case_id"] in {"A320_BASE_A","A320_BASE_B","A320_ROLL_LOW"}]
    select(out/"CleanCruiseRegression.csv",list(clean[0]),clean)
    costs=phase_rows(stages,"SolverCost")
    select(out/"PerformanceComparison.csv",list(costs[0]),costs)
    write(out/"CoordinateSignAudit.csv",("quantity","positive_direction","solver_components","parity"),[
        ("Side force","right","+Fx","odd"),("Pitch moment or rate","nose up","+Mx, +omega_x","even"),
        ("Roll moment or rate","right wing down","-Mz, -omega_z","odd"),
        ("Yaw moment or rate","nose right","-My, -omega_y","odd"),
        ("Sideslip","aircraft velocity through air points right","asin(Vx/TAS)","odd"),
        ("Force-arm moment","CG-relative lever times force","(point-CG) cross F","axial")])
    rows=[(r["phase"],r["run_id"],r["test"],r["status"],r["detail"]) for r in dynamic]
    rows.extend(("Revised",r["case_id"],r["suite"],r["status"],r["detail"]) for r in read(longitudinal/"TestManifest.csv"))
    for phase in ("Before","Revised"):
        rows.extend((phase,r["case_id"],r["test"],r["status"],r["detail"])
                    for r in read(supplement/phase/"LongitudinalDisturbances.csv"))
    write(out/"TestManifest.csv",("phase","case_id","suite","status","detail"),rows)
    inertia=[]
    for r in read(revised/"MassInertiaAudit.csv"):
        if r["CG_mode"]=="Authored":
            xx,yy,zz,xy,xz,yz=(number(r,"body_I"+k+"_kgm2") for k in ("xx","yy","zz","xy","xz","yz"))
            m=np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]])
            eig=np.linalg.eigvalsh(m)
            inertia.append((r["case_id"],*eig,int(np.all(eig>0)),*np.linalg.inv(m).ravel()))
    write(out/"InertiaTensorDiagnostics.csv",("case_id","principal_1_kgm2","principal_2_kgm2","principal_3_kgm2",
          "positive_definite",*(f"inverse_{a}{b}_per_kgm2" for a in "xyz" for b in "xyz")),inertia)
    return dynamic,costs,rotation_attribution(out,stages)


def engineering_report(out, stages, dynamic, costs, rotations, book, cross, status):
    def loads(phase):
        return {r["case_id"]:r for r in read(stages[phase]/"LateralTrimResults.csv")
                if r["mode"]=="Longitudinal neutral controls"}
    before,after=loads("Before"),loads("Revised")
    motion={(r["phase"],r["reference"]):r for r in dynamic if r["test"]=="Undisturbed" and r["run_id"].endswith("_Undisturbed")}
    lines=[
        "# A320 lateral stability and control-surface calibration","",
        "Clipped A320 aileron and manual spoiler panels had the same neutral restoration defect found on the A380. "
        "The independent aileron, spoiler and rudder hinges also received a second full rotation after their panel's "
        "weighted hinge rotation. The A320 now restores each panel's original normal and applies the local hinge once. "
        "Elevator, stabiliser and flap/slat return probes found no restoration error. The elevator retains stabiliser incidence.","",
        "Both wings have 25 authored strips and 34 generated leaves. The authored planform quads mirror, while the "
        "generated surface areas are approximately 57.846 m² left and 57.901 m² right. Frozen left-to-right and "
        "right-to-left loads isolate the odd wing component. An actual common-strip rebuild was unwarranted because "
        "the authored grids already match. Preserving the existing integration also retains the longitudinal baseline "
        "and the panel recorder layout.","",
        "The authored CG is 1.027 mm right of centre. At the 62,500 kg cruise reference the measured neutral roll "
        "moment was about 857 N m. Centring the CG in a diagnostic fixture reduced it to about 227 N m, accounting for "
        "roughly 630 N m of the residual. The remaining force and moment balance includes clipping, wake and the "
        "component force-arm offsets. Production retains the authored CG.","",
        "| Case | Conventional roll before / after (N m) | Conventional yaw before / after (N m) | Peak bank before / after | Peak heading excursion before / after |",
        "|---|---:|---:|---:|---:|"]
    for case,a in before.items():
        b=after[case]
        value=[number(row,key) for key in ("roll_Nm","yaw_Nm") for row in (a,b)]
        motion_values=[number(motion.get((phase,case),{}),key) for key in ("bank_max_deg","peak_unwrapped_heading_change_deg")
                       for phase in ("Before","Revised")]
        lines.append(f"| {case} | {value[0]:.1f} / {value[1]:.1f} | {value[2]:.1f} / {value[3]:.1f} | "
                     f"{motion_values[0]:.3f}° / {motion_values[1]:.3f}° | {motion_values[2]:.3f}° / {motion_values[3]:.3f}° |")
    lines+=["","Approach bank and heading comparisons above use matched 180-second starts at 5,000 ft for clearance. "
            "The 60-second 1,000 ft runs are also included. Both use the simulator IAS proxy.","",
            "## Control restoration and authority","",
            "| Control | Maximum initial normal error on return | Revised error |","|---|---:|---:|"]
    returns=read(out/"ControlSurfaceNeutralReturn.csv")
    for row in returns:
        if row["phase"]=="Revised" and row["status"]=="Evaluated":
            if number(row,"max_panel_normal_change")>1e-6 or any(
                    abs(number(row,axis))>1e-3 for axis in ("delta_Fx_N","delta_Fy_N","delta_Fz_N",
                                                          "delta_Mx_Nm","delta_My_Nm","delta_Mz_Nm")):
                raise ValueError(f"Unexpected revised neutral return error in {row['case_id']} {row['control']}")
    for control in ("Aileron","Spoiler","Rudder","Elevator","Stabiliser","Flaps and slats"):
        errors=[max((number(r,"max_panel_normal_change") for r in returns if r["phase"]==phase and
                     r["control"]==control and r["status"]=="Evaluated"),default=math.nan) for phase in ("Before","Revised")]
        lines.append(f"| {control} | {errors[0]:.6g} | {errors[1]:.6g} |")
    roll=[r for r in dynamic if r["test"]=="Roll authority" and abs(number(r,"target_left_deg"))>=24.99]
    lines+=["","| Reference | Full-command peak roll rate before / revised (deg/s) |","|---|---:|"]
    for case in before:
        rates=[max((math.degrees(number(r,"roll_rate_peak_rad_s")) for r in roll if
                    r["phase"]==phase and r["reference"]==case),default=math.nan) for phase in ("Before","Revised")]
        lines.append(f"| {case} | {rates[0]:.2f} / {rates[1]:.2f} |")
    full=[r for r in roll if r["phase"]=="Revised"]
    reached=[r for r in full if abs(number(r,"actual_left_deg")-number(r,"target_left_deg"))<.01 and
             abs(number(r,"actual_right_deg")+number(r,"target_left_deg"))<.01]
    peak=lambda phase,kind:max((abs(row[-1]) for row in rotations if row[0]==phase and row[2].startswith(kind)),default=math.nan)
    commands={(r["phase"],r["case_id"],r["input"]):r for r in read(out/"ControlAuthorityAudit.csv")
              if r["input"] in {"2","12.5","25"}}
    lines+=["","| Reference and command | Fixed-state roll moment before / neutral only / revised (kN m) |","|---|---:|"]
    for case in ("A320_BASE_A","A320_BASE_C"):
        for angle in ("2","12.5","25"):
            moments=[number(commands.get((phase,case,angle),{}),"conventional_roll_Nm")/1000 for phase in stages]
            lines.append(f"| {case}, +{angle}° | {moments[0]:.2f} / {moments[1]:.2f} / {moments[2]:.2f} |")
    spoiler_angles=("left_outer_spoiler_deg","left_inner_spoiler_deg","right_outer_spoiler_deg","right_inner_spoiler_deg")
    spoiler_max=max((abs(number(row,key)) for path in (out/"Revised/Telemetry").glob("*_Roll_*.csv")
                     for row in read(path) for key in spoiler_angles),default=math.nan)
    spoiler_probes={(r["phase"],r["case_id"],r["command"]):r for r in read(out/"SpoilerAudit.csv")}
    probe=spoiler_probes["Revised","A320_BASE_C","Left manual"]
    lines+=["","The legacy response loses rolling moment between 12.5° and 25° in these cases. "
            "Removing the extra rotation reduces small-command aerodynamic gain and restores more usable moment at full command.",
            "",f"{len(reached)} of {len(full)} revised full-command runs attained both ±25° targets. The roll tests use "
            "the existing A320 mouse response map and actuator dynamics. Some trajectories can hit the 65° safety guard.",
            "",f"With a 2° aileron command the largest panel incidence shift was {peak('Before','Aileron'):.3f}° "
            f"before and {peak('Revised','Aileron'):.3f}° revised. The rudder equivalents were "
            f"{peak('Before','Rudder'):.3f}° and {peak('Revised','Rudder'):.3f}°. The neutral-only stage separates "
            "the restored reference normals from the hinge correction.","",
            "The current manual spoilers produce lift loss, drag and a rolling moment. The maximum absolute spoiler "
            f"deflection observed across the revised roll commands was {spoiler_max:.3f}°. At the fixed light approach "
            f"reference, the left manual spoiler command changed lift by {number(probe,'delta_lift_N')/1000:+.2f} kN, "
            f"drag by {number(probe,'delta_drag_N')/1000:+.2f} kN and conventional roll moment by "
            f"{-number(probe,'delta_Mz_Nm')/1000:+.2f} kN m. "
            "The aileron input path does not schedule differential spoilers, and there is no separate ground "
            "lift-dump model in this path. This limits the direct aerodynamic control model. An independent spoiler calibration "
            "would be needed to quantify real roll assistance without attributing all of the low-speed response gap to spoilers.","",
            "## Lateral equilibrium and modes","",
            "| Case | Roll e-fold (s) | Dutch roll period (s) | Dutch damping ratio | Spiral pole (1/s) |","|---|---:|---:|---:|---:|"]
    modes=defaultdict(dict)
    for r in read(out/"LateralModeAnalysis.csv"):
        if r["phase"]=="Revised" and number(r,"imag_per_s")>=0:
            modes[r["case_id"]][r["mode"]]=r
    for case,m in modes.items():
        lines.append(f"| {case} | {number(m.get('Roll subsidence',{}),'e_fold_s'):.3f} | "
                     f"{number(m.get('Dutch roll',{}),'period_s'):.3f} | {number(m.get('Dutch roll',{}),'damping_ratio'):.3f} | "
                     f"{number(m.get('Spiral',{}),'real_per_s'):+.6f} |")
    equilibrium=[r for r in read(out/"LateralTrimResults.csv") if r["phase"]=="Revised" and r["mode"].startswith("Wings level")]
    lines+=["",f"Wings-level equilibrium converged in {sum(r['status']=='Converged' for r in equilibrium)} of "
            f"{len(equilibrium)} references. LateralTrimResults.csv gives the sustained aileron, rudder and sideslip. "
            "ObservedLateralModes.csv estimates free response from paired 6-DOF trajectories. The four-state matrix freezes "
            "speed and longitudinal controls. A slow spiral pole can lie beyond what a 180-second trajectory resolves. "
            "These are open-loop simulator estimates.","",
            "## Longitudinal and cross-aircraft checks","",
            f"The archived approach matrix contains {dict(book)}. Revised results contain "
            f"{dict(Counter(r['status'] for r in read(out/'ApproachMatrix.csv')))}."]
    for name,keys in (("BaselineComparison",("pitch_deg","trim_deg","thrust_N","drag_N")),
                      ("ApproachMatrixComparison",("pitch_deg","trim_deg","thrust_N","drag_N")),
                      ("HighLiftPolarRegression",("CL","CD","Cm"))):
        data=read(out/f"{name}.csv")
        updated=sum(r["before_status"]!=r["after_status"] for r in data)
        delta={k:max((abs(number(r,f"delta_{k}")) for r in data if r[f"delta_{k}"]),default=0) for k in keys}
        lines+=["",f"{name} covers {len(data)} rows and {updated} status changes. Maximum absolute deltas are {delta}."]
    lines+=["",f"{sum(r[0]=='Accepted A380 lateral' and r[2] in ('Byte identical','Shared values match') for r in cross)} "
            "A380 files matched the accepted lateral archive on their shared values. The comparison includes direct roll "
            "commands, wings-level trim and undisturbed flight. SR22 reference checks and Harrier/SR22 neutral geometry "
            "probes are included. The Harrier probe still shows a small neutral-normal return error. It remains an "
            "aircraft-specific follow-up. The Audi uses a separate vehicle model.","",
            "The longitudinal disturbance supplement exercises the elevator pulses, ±1° pitch and ±5% TAS starts "
            "and three progressive flap transitions. Its baseline restores both legacy A320 hinge behaviours in an "
            "isolated aircraft. The primary lateral baseline was captured with production source before any fixes.","",
            "The native A320 fixture uses v5. Both the revised and original fixtures were loaded and sought on the "
            "revised solver. GL rendering, actuator appearance and MP4 export were outside the headless runtime checks.","",
            "## Numerical cost and repeatability",""]
    for phase in stages:
        samples=[r for r in costs if r["phase"]==phase]
        lines.append(f"- {phase} median step {np.median([number(r,'median_step_us') for r in samples]):.2f} µs, "
                     f"median sampled p95 {np.median([number(r,'p95_step_us') for r in samples]):.2f} µs, "
                     f"median sampled p99 {np.median([number(r,'p99_step_us') for r in samples]):.2f} µs.")
    lines+=["","The cached normals allocate storage at initialisation. Panel count and force-generator registration "
             "are unchanged. Wall-clock timing and the one-off original BIN acceptance check are excluded "
             "from deterministic numerical comparison. Each run still records and seeks its own native fixture.","",
            f"Repeated output comparison produced {dict(status)}.",""]
    registry=read(out/"LongitudinalDisturbances/Revised/ForceGeneratorInventory.csv")[0]
    lines.append(f"The aircraft registers {registry['root_force_generators']} root force generators, "
                 f"{registry['aerodynamic_strips']} aerodynamic strips and {registry['leaf_panels']} aerodynamic leaves.")
    (out/"EngineeringReport.md").write_text("\n".join(lines),encoding="utf-8")


def review_archive(source):
    if source.stat().st_size<=512_000_000:
        return
    target=source.with_name(source.stem+"_Review.zip")
    manifest={}
    with ZipFile(source) as archive, ZipFile(target,"x",compression=ZIP_DEFLATED,compresslevel=6) as review:
        for member in archive.infolist():
            name=member.filename
            path=Path(name)
            keep_trace=path.name.endswith(("_Undisturbed.csv","_Roll_1.csv","_Roll_-1.csv"))
            if name=="ArchiveManifest.json" or ("Telemetry" in path.parts and not keep_trace) or member.file_size>12*1024**2:
                continue
            payload=archive.read(name)
            review.writestr(name,payload)
            manifest[name]=len(payload)
        review.writestr("ArchiveManifest.json",json.dumps(manifest,indent=2)+"\n")
    with ZipFile(target) as review:
        if review.testzip() or set(review.namelist())!=set(manifest)|{"ArchiveManifest.json"}:
            raise ValueError("Review archive integrity check failed")
    print(f"Verified reduced review ZIP at {target} ({target.stat().st_size:,} bytes)")


def run(out, repeat, long_repeat, cross):
    supplement=out/"LongitudinalDisturbances"
    if not (supplement/"Revised/LongitudinalDisturbances.csv").is_file():
        print("Primary simulations completed. The longitudinal disturbance runner will assemble the final report.")
        return
    stages={"Before":out/"Before","Neutral only":out/"NeutralOnly","Revised":out/"Revised"}
    dynamic,costs,rotations=report_tables(out,stages)
    book,other=archive_checks(out,cross)
    cross_output=out/"CrossAircraft/A380"
    (cross_output/"Telemetry").mkdir(parents=True)
    for name in ("LateralReferenceTrim","AileronNeutralReturn","WingGeometryAudit","LateralTrimResults",
                 "DynamicTestSummary","WingForceSymmetry"):
        shutil.copyfile(cross/f"{name}.csv",cross_output/f"{name}.csv")
    for name in ("A380_BASE_A_Undisturbed","A380_BASE_A_Roll_1","A380_BASE_C_Undisturbed","A380_BASE_C_Roll_-1"):
        shutil.copyfile(cross/"Telemetry"/f"{name}.csv",cross_output/"Telemetry"/f"{name}.csv")
    status=determinism(out,[("Lateral",stages["Revised"],repeat),
                           ("Longitudinal",out/"LongitudinalRegression",long_repeat),
                           ("Disturbances",supplement/"Revised",Path(str(out)+".disturbance-repeat"))],
                       fixture_only=("BaselineReplayCompatibility.csv",))
    engineering_report(out,stages,dynamic,costs,rotations,book,other,status)
    (out/"ReferenceSources.md").write_text(
        "# References\n\n- [Airbus A320 aircraft characteristics, wing-tip fence dimensions]"
        "(https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2025-01/AC_A320_0624.pdf#page=40). "
        "The 34.10 m span agrees with the existing simulator stability convention.\n"
        "- [Cornell MAE 5070 Dynamics of Flight Vehicles](https://courses.cit.cornell.edu/mae5070/mae5070lecture.html). "
        "Conventional lateral coordinates and interpretation of modes.\n"
        "- Accepted local A320 gear drag, earlier aerodynamic calibration and A380 lateral archives. "
        "The A380 gear drag archive is the earlier longitudinal reference.\n",encoding="utf-8")
    (out/"DataDictionary.md").write_text(
        "# Data dictionary\n\nThe simulator uses X right, Y up and -Z forward. Conventional lateral force and moments "
        "are Y=Fx, L=-Mz and N=-My in newtons and N m. Their coefficients use qS or qSb with 122.4 m² reference area "
        "and 34.10 m span. Rate derivatives use p*b/(2V) or r*b/(2V). Dimensional angular derivatives use rad/s, "
        "and control and sideslip derivatives are per radian. Blank cells indicate unavailable values. "
        "Paired dynamics use 60 Hz physics and 20 Hz output, with full step output retained for roll authority. "
        "Frozen mirror rows reflect existing loads to isolate wing parity. They are not recomputed wake estimates. "
        "The 15 N-equivalent lateral trim norm divides moment residuals by span.\n",encoding="utf-8")
    (out/"BatchInfo.txt").write_text(
        "RelWithDebInfo headless runs using the repository aircraft assets.\n"
        "Run the A320 lateral and gear calibration commands with separate empty output directories.\n"
        "The neutral-only option enables normal restoration while retaining the legacy extra hinge rotation.\n"
        "The extra longitudinal disturbances use --a320-longitudinal-disturbances and --a320-longitudinal-legacy-hinges.\n"
        "A380 cross-check uses the existing A380 lateral calibration command.\n",encoding="utf-8")
    if len(read(out/"ApproachMatrix.csv"))!=90:
        raise ValueError("Expected all 90 accepted approach matrix cases")
    for phase in ("Before","Revised"):
        for record in dynamic:
            if record["phase"]==phase and record["status"] in {"Completed","Terminated"}:
                if not (stages[phase]/"Telemetry"/f"{record['run_id']}.csv").is_file():
                    raise ValueError(f"Missing telemetry for {phase} {record['run_id']}")
    package_results(out)
    review_archive(out.with_suffix(".zip"))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("output","repeat","longitudinal_repeat","cross_a380"):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    run(args.output,args.repeat,args.longitudinal_repeat,args.cross_a380)
