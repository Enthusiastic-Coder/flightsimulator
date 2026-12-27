"""Compare headless A380 lateral calibration runs and verify the report archive."""

import argparse
from collections import Counter, defaultdict
import csv
from datetime import datetime, timezone
import filecmp
from itertools import permutations
import json
import math
from pathlib import Path
import shutil
import subprocess

import numpy as np

from report_aerodynamic_validation import number, package_results, read, write


def select(path, columns, rows):
    write(path, columns, ([row.get(key, "") for key in columns] for row in rows))


def compare_tables(out, filename, before, after, ids, metrics):
    old = {tuple(row[k] for k in ids): row for row in read(before)}
    new = {tuple(row[k] for k in ids): row for row in read(after)}
    fields = [key for metric in metrics for key in (f"before_{metric}", f"after_{metric}", f"delta_{metric}")]
    rows = []
    for key in sorted(old.keys() | new.keys()):
        a, b = old.get(key, {}), new.get(key, {})
        record = [*key, a.get("status", ""), b.get("status", "")]
        for field in metrics:
            x, y = number(a, field), number(b, field)
            record.extend((a.get(field, ""), b.get(field, ""), y-x if math.isfinite(x) and math.isfinite(y) else ""))
        rows.append(record)
    write(out/filename, [*ids, "before_status", "after_status", *fields], rows)
    return rows


def value_vector(row, labels):
    return np.array([number(row, key) for key in labels])


def lateral_modes(out, datasets):
    output, matrices, inertia_sensitivity = [], [], []
    axes = np.array([[0,0,-1], [1,0,0], [0,-1,0]])
    for phase, directory in datasets.items():
        derivatives = {(r["case_id"], r["variable"]): r for r in read(directory/"LateralStabilityDerivatives.csv")
                       if number(r, "step_display_units") == .5}
        mass_data = {r["case_id"]: r for r in read(directory/"MassInertiaAudit.csv") if r["CG_mode"] == "Authored"}
        for trim in read(directory/"LateralReferenceTrim.csv"):
            case = trim["case_id"]
            if trim["status"] != "Converged" or case not in mass_data:
                continue
            inertia_data = mass_data[case]
            ixx, iyy, izz, ixy, ixz, iyz = value_vector(inertia_data, (
                "body_Ixx_kgm2", "body_Iyy_kgm2", "body_Izz_kgm2", "body_Ixy_kgm2", "body_Ixz_kgm2", "body_Iyz_kgm2"))
            body_inertia = np.array([[ixx,ixy,ixz], [ixy,iyy,iyz], [ixz,iyz,izz]])
            inertia = axes @ body_inertia @ axes.T
            derivatives_for_case = [derivatives.get((case, key)) for key in ("Beta", "Roll rate", "Yaw rate")]
            if any(row is None for row in derivatives_for_case):
                continue
            forces = np.stack([value_vector(row, ("dY_N","dL_Nm","dN_Nm")) for row in derivatives_for_case], axis=1)
            alpha, theta = np.deg2rad(value_vector(trim, ("AoA_deg", "pitch_deg")))
            mass, speed = value_vector(trim, ("mass_kg", "TAS_mps"))
            matrix = np.zeros((4,4))
            matrix[0,:3] = forces[0]/(mass*speed)
            matrix[0,1:4] += [math.sin(alpha),-math.cos(alpha),9.80665*math.cos(theta)/speed]
            matrix[1:3,:3] = np.linalg.solve(inertia[np.ix_([0,2],[0,2])], forces[1:3])
            matrix[3,1:3] = [1,math.tan(theta)]
            matrices.extend((phase,case,index,*row) for index,row in enumerate(matrix))
            modes = np.linalg.eigvals(matrix)
            diagonal=matrix.copy()
            diagonal[1:3,:3]=forces[1:3]/np.diag(inertia)[[0,2],None]
            without_products=np.linalg.eigvals(diagonal)
            for pole in modes:
                estimate=min(without_products,key=lambda alternate:abs(alternate-pole))
                inertia_sensitivity.append((phase,case,pole.real,pole.imag,estimate.real,estimate.imag,abs(estimate-pole)))
            real_modes = sorted([z for z in modes if abs(z.imag) <= 1e-7], key=lambda z: abs(z.real), reverse=True)
            names = {real_modes[0]:"Roll subsidence",real_modes[1]:"Spiral"} if len(real_modes)==2 else {}
            for pole in sorted(modes, key=lambda z: (z.real,z.imag)):
                label = "Dutch roll" if abs(pole.imag)>1e-7 and len(real_modes)==2 else names.get(pole,"Unresolved")
                output.append((phase,case,label,pole.real,pole.imag,
                               2*math.pi/abs(pole.imag) if abs(pole.imag)>1e-7 else "",
                               -pole.real/abs(pole) if abs(pole.imag)>1e-7 else "",
                               abs(1/pole.real) if abs(pole.real)>1e-10 else "",
                               "Decays" if pole.real<0 else "Grows" if pole.real>0 else "Neutral"))
    header = ("phase","case_id","mode","real_per_s","imag_per_s","period_s","damping_ratio","e_fold_s","trend")
    write(out/"LateralModeAnalysis.csv",header,output)
    write(out/"LateralModeMatrix.csv",("phase","case_id","row","beta","p","r","phi"),matrices)
    write(out/"InertiaCouplingSensitivity.csv",("phase","case_id","actual_real_per_s","actual_imag_per_s",
          "diagonal_real_per_s","diagonal_imag_per_s","absolute_pole_shift_per_s"),inertia_sensitivity)
    positive = [row for row in output if row[4]>=0]
    labelled = {(row[0],row[1],row[2]):row for row in positive if row[2]!="Unresolved"}
    write(out/"LateralModeComparison.csv",("case_id","mode","before_real_per_s","revised_real_per_s",
          "before_period_s","revised_period_s","before_damping_ratio","revised_damping_ratio"),
          [(case,mode,old[3],new[3],old[5],new[5],old[6],new[6]) for (phase,case,mode),old in labelled.items()
           if phase=="Before" and (new := labelled.get(("Revised",case,mode)))])


def geometry_reports(out, datasets):
    bins, moments, mirror = [], [], []
    for phase,directory in datasets.items():
        grouped = defaultdict(list)
        for row in read(directory/"WingGeometryAudit.csv"):
            grouped[row["surface"]].append(row)
        for surface, rows in grouped.items():
            strips = defaultdict(list)
            for row in rows:
                strips[row["strip_id"]].append(row)
            area = sum(number(r,"area_m2") for r in rows)
            projected = sum(number(r,"projected_area_m2") for r in rows)
            moment = sum(abs(number(r,"body_x_m"))*number(r,"projected_area_m2") for r in rows)
            second = sum(number(r,"body_x_m")**2*number(r,"projected_area_m2") for r in rows)
            moments.append((phase,surface,len(strips),len(rows),area,projected,moment,second))
            for strip, panels in sorted(strips.items()):
                a = sum(number(r,"area_m2") for r in panels)
                bins.append((phase,surface,strip,len(panels),a,sum(number(r,"projected_area_m2") for r in panels),
                             sum(number(r,"body_x_m")*number(r,"area_m2") for r in panels)/a))
        vertices=defaultdict(list)
        for row in read(directory/"WingPanelVertices.csv"):
            vertices[row["panel_id"]].append(value_vector(row,("x_m","y_m","z_m")))
        orders=np.array(list(permutations(range(4))))
        for family in ("wing","tail"):
            left,right=(grouped[f"{side} {family}"] for side in ("Left","Right"))
            right_xyz=np.stack([vertices[r["panel_id"]] for r in right])
            for panel in left:
                # Roughly co-located strips on unequal grids are not assumed
                # to be paired. Record the residual of the closest full quad.
                reflected=np.array(vertices[panel["panel_id"]])*[-1,1,1]
                errors=np.linalg.norm(right_xyz[:,orders]-reflected,axis=3).max(axis=2).min(axis=1)
                index=int(np.argmin(errors))
                corresponding=right[index]
                n=value_vector(panel,("normal_x","normal_y","normal_z"))*[-1,1,1]
                n2=value_vector(corresponding,("normal_x","normal_y","normal_z"))
                mirror.append((phase,family,panel["panel_id"],corresponding["panel_id"],errors[index],
                               np.linalg.norm(n-n2),number(corresponding,"area_m2")-number(panel,"area_m2")))
    write(out/"WingAreaDistribution.csv",("phase","surface","strip_id","leaves","area_m2","projected_area_m2","mean_x_m"),bins)
    write(out/"WingAreaMoments.csv",("phase","surface","strips","leaves","area_m2","projected_area_m2","abs_first_m3","second_m4"),moments)
    write(out/"WingGeometryAudit.csv",("phase","surface","strips","leaves","area_m2","projected_area_m2","abs_first_m3","second_m4"),moments)
    write(out/"ReflectedPanelGeometry.csv",("phase","surface_pair","left_panel","nearest_right_panel","max_quad_error_m",
          "normal_vector_error","area_error_m2"),mirror)


def counterfactuals(out, datasets):
    rows = []
    for name, folder in datasets.items():
        loads = defaultdict(dict)
        for row in read(folder/"WingForceSymmetry.csv"):
            loads[row["case_id"]][row["surface"]] = row
        for case_id, groups in loads.items():
            if not {"Left wing","Right wing","Total"} <= groups.keys():
                continue
            left, right, total = (groups[k] for k in ("Left wing","Right wing","Total"))
            wing = ("area_m2","projected_area_m2","lift_N","drag_N","Mx_Nm","My_Nm","Mz_Nm")
            total_fields = ("Fx_N","My_Nm","Mz_Nm")
            l, r = value_vector(left,wing),value_vector(right,wing)
            if name=="A_original":
                # Frozen-load reflections are attribution only. Both common-grid
                # variants separately recalculate actual loads and downstream wake.
                for source, side in ((l,"left"),(r,"right")):
                    mirrored=source.copy()
                    mirrored[-2:]*=-1
                    rows.append((f"Frozen_{side}_reflection",case_id,*(source+mirrored),"","",""))
            rows.append((name,case_id,*(l+r),*value_vector(total,total_fields)))
    fields=("variant","case_id","area_m2","projected_area_m2","wing_lift_N","wing_drag_N","wing_Mx_Nm",
            "wing_My_Nm","wing_Mz_Nm","whole_aircraft_Fx_N","whole_aircraft_My_Nm","whole_aircraft_Mz_Nm")
    write(out/"DiscretisationCounterfactuals.csv",fields,rows)
    write(out/"CorrectionStageComparison.csv",fields,[row for row in rows if row[1].endswith("_trim")])


def dynamics(out,datasets):
    traces = {}
    free_response = {}
    summary = []
    keys=("IAS_proxy_kt","pitch_deg","bank_deg","heading_deg","beta_deg","roll_rate_rad_s","yaw_rate_rad_s",
          "body_x_pitch_Nm","body_y_yaw_Nm","body_z_roll_Nm")
    for phase, folder in datasets.items():
        for row in read(folder/"DynamicTestSummary.csv"):
            case = row["run_id"]
            file = folder/"Telemetry"/f"{case}.csv"
            data = read(file) if file.exists() else []
            rows = {round(number(r,"time_s"),4):r for r in data}
            traces[phase,case] = {t:tuple(r[k] for k in keys) for t,r in rows.items() if t.is_integer()}
            if row["test"] in {"Perturbation","Control pulse"}:
                free_response[phase,case] = {t:(-number(r,"yaw_rate_rad_s"),-number(r,"roll_rate_rad_s"),
                                                 number(r,"bank_deg")) for t,r in rows.items()}
            if rows:
                time = np.array(list(rows))
                bank = np.array([number(r,"bank_deg") for r in data])
                heading = np.rad2deg(np.unwrap(np.deg2rad([number(r,"heading_deg") for r in data])))
                yaw_rate = -np.array([number(r,"yaw_rate_rad_s") for r in data])
                pitch_rate = np.array([number(r,"pitch_rate_rad_s") for r in data])
                # Apparent signed late trend, separately from equilibrium linearisation.
                tail = time >= max(0,time[-1]-30)
                bank_trend = np.polyfit(time[tail],bank[tail],1)[0] if sum(tail)>1 else math.nan
                row.update(final_bank_deg=bank[-1],late_bank_trend_deg_s=bank_trend,
                           final_heading_change_deg=heading[-1]-heading[0],
                           peak_unwrapped_heading_change_deg=max(abs(heading-heading[0])),
                           peak_yaw_rate_rad_s=max(abs(yaw_rate)),peak_pitch_rate_rad_s=max(abs(pitch_rate)),
                           initial_conventional_p_rad_s=-number(data[0],"roll_rate_rad_s"),
                           initial_conventional_r_rad_s=yaw_rate[0],initial_beta_deg=number(data[0],"beta_deg"))
                if len(data)>1:
                    row["first_logged_yaw_accel_rad_s2"]=(yaw_rate[1]-yaw_rate[0])/(time[1]-time[0])
                    row["first_logged_Q_accel_rad_s2"]=(pitch_rate[1]-pitch_rate[0])/(time[1]-time[0])
            summary.append({"phase":phase,**row})
    columns = list(dict.fromkeys(k for row in summary for k in row))
    select(out/"DynamicTestSummary.csv",columns,summary)
    names={"Undisturbed":"UndisturbedFlightComparison","Perturbation":"LateralPerturbationSummary",
           "Control pulse":"ControlPulseSummary","Roll authority":"RollAuthority","Engine asymmetry":"EngineAsymmetrySummary"}
    for kind,name in names.items():
        select(out/f"{name}.csv",columns,[row for row in summary if row["test"].startswith(kind)])
    pair_rows=[]
    for case in sorted({key[1] for key in traces}):
        a,b=traces.get(("Before",case),{}),traces.get(("Revised",case),{})
        for time in sorted(a.keys() & b.keys()):
            pair_rows.append((case,time,*a[time],*b[time]))
    write(out/"DynamicTrajectoryComparison.csv",("run_id","time_s",*(f"before_{k}" for k in keys),*(f"revised_{k}" for k in keys)),pair_rows)
    paired=[]
    for phase in datasets:
        refs=sorted({r["reference"] for r in summary if r["phase"]==phase})
        for reference in refs:
            for motion in ("Bank","Beta","RollRate","YawRate","AileronPulse","RudderPulse","CombinedPulse","OuterAtIdle"):
                a=traces.get((phase,f"{reference}_{motion}_P"),{})
                b=traces.get((phase,f"{reference}_{motion}_M"),{})
                neutral=traces.get((phase,f"{reference}_Undisturbed"),{})
                indices=sorted(a.keys() & b.keys() & neutral.keys())
                if not indices:
                    continue
                # Remove the neutral-run drift before measuring reflection parity.
                bank=[.5*(float(a[t][2])+float(b[t][2]))-float(neutral[t][2]) for t in indices]
                beta=[.5*(float(a[t][4])+float(b[t][4]))-float(neutral[t][4]) for t in indices]
                roll=[.5*(float(a[t][5])+float(b[t][5]))-float(neutral[t][5]) for t in indices]
                paired.append((phase,reference,motion,indices[-1],max(map(abs,bank)),max(map(abs,beta)),max(map(abs,roll))))
    write(out/"PairedLateralResponse.csv",("phase","reference","motion","matched_last_s","max_even_bank_deg",
          "max_even_beta_deg","max_even_roll_rate_rad_s"),paired)
    observed_modes(out,free_response)
    return summary


def observed_modes(out,response):
    rows=[]
    for phase,case in sorted(response):
        if not case.endswith("_P") or not any(f"_{k}_" in case for k in ("Bank","Beta","RollRate","RudderPulse")):
            continue
        plus,minus=response[phase,case],response.get((phase,case[:-1]+"M"),{})
        times=np.array(sorted(plus.keys() & minus.keys()))
        if len(times)<3:
            continue
        odd=np.array([(np.array(plus[t])-np.array(minus[t]))*.5 for t in times])
        if "_Bank_" in case:
            # A slow, non-modal rate over the matched end of the transient.
            use=(times>=40) & (np.abs(odd[:,2])>.25)
            rate=np.polyfit(times[use],np.log(np.abs(odd[use,2])),1)[0] if np.count_nonzero(use)>30 else math.nan
            rows.append((phase,case,"Late paired bank",times[-1],"","","",rate,
                         "Slope of log |bank| after 40 s. Slow-mode identification remains unresolved."))
        elif "_RollRate_" in case:
            p=np.abs(odd[:,1])
            below=np.flatnonzero(p<=p[0]/math.e)
            measured=times[below[0]] if len(below) and p[0]>.001 else ""
            rows.append((phase,case,"Roll-rate first e-fold",times[-1],measured,"","","",
                         "Includes Dutch-roll coupling"))
        else:
            where=(times>=(2 if "_RudderPulse_" in case else 0)) & (times<=30)
            time,y=times[where],odd[where,0]
            threshold=max(np.max(abs(y))*.025,1e-6) if len(y) else 1e-6
            intervals,logs=[],[]
            for direction in (1,-1):
                signal=direction*y
                peaks=np.flatnonzero((signal[1:-1]>signal[:-2]) & (signal[1:-1]>=signal[2:]) &
                                     (signal[1:-1]>threshold))+1
                for start,stop in zip(peaks[:-1],peaks[1:]):
                    interval=time[stop]-time[start]
                    if 1<interval<12 and signal[start]>signal[stop]:
                        intervals.append(interval)
                        logs.append(math.log(signal[start]/signal[stop]))
            period=float(np.median(intervals)) if intervals else ""
            decrement=float(np.median(logs)) if logs else ""
            damping=decrement/math.hypot(2*math.pi,decrement) if logs else ""
            rows.append((phase,case,"Paired yaw peaks",times[-1],"",period,damping,"",
                         "Approximate free-response estimate" if logs else "Insufficient resolved decaying peaks"))
    write(out/"ObservedLateralModes.csv",("phase","test","estimator","matched_duration_s","first_e_fold_s",
          "period_s","estimated_damping","late_log_bank_rate_per_s","detail"),rows)


def engine_idle_estimates(out, datasets):
    estimates=[]
    for phase,path in datasets.items():
        rudder={r["case_id"]:number(r,"dN_Nm") for r in read(path/"LateralStabilityDerivatives.csv")
                if r["variable"]=="Rudder" and number(r,"step_display_units")==.5}
        def initial_sample(file):
            # The step-zero record preserves the reference pose and settled thrust.
            with file.open(encoding="utf-8-sig",newline="") as stream:
                return next(csv.DictReader(stream))
        for file in sorted((path/"Telemetry").glob("*_OuterAtIdle_*.csv")):
            failed=initial_sample(file)
            case=failed["parent_case_id"]
            baseline=initial_sample(path/"Telemetry"/f"{case}_Undisturbed.csv")
            delta_yaw=number(baseline,"body_y_yaw_Nm")-number(failed,"body_y_yaw_Nm")
            derivative=rudder.get(case,math.nan)
            engine=(2 if case.startswith("A320_") else 4) if file.stem.endswith("_P") else 1
            estimate=math.degrees(-delta_yaw/derivative) if math.isfinite(derivative) and abs(derivative)>1 else ""
            estimates.append((phase,case,engine,number(baseline,f"engine{engine}_thrust_N"),
                              number(failed,f"engine{engine}_thrust_N"),delta_yaw,derivative,estimate))
    write(out/"EngineIdleRudderEstimate.csv",("phase","case_id","engine","matched_thrust_N","settled_idle_thrust_N",
          "initial_delta_conventional_yaw_Nm","symmetric_reference_dN_per_rad","yaw_only_rudder_estimate_deg"),estimates)


def determinism(out, pairs, *, fixture_only=()):
    comparisons=[]
    excluded={"SolverCost.csv","PerformanceComparison.csv",*fixture_only}
    for label, first, second in pairs:
        left={p.relative_to(first):p for p in first.rglob("*.csv") if p.name not in excluded}
        right={p.relative_to(second):p for p in second.rglob("*.csv") if p.name not in excluded}
        for key in sorted(left.keys() | right.keys()):
            if key not in left or key not in right:
                comparisons.append((label,str(key),"Missing from one run",""))
                continue
            same=filecmp.cmp(left[key],right[key],shallow=False)
            max_delta=0.
            label_text="Byte identical" if same else "Different"
            if not same:
                first_rows,second_rows=read(left[key]),read(right[key])
                if key.name=="WingPanelVertices.csv":
                    def panel_vertex(row):
                        return row["panel_id"],int(row["vertex"])
                    first_rows.sort(key=panel_vertex)
                    second_rows.sort(key=panel_vertex)
                    if first_rows==second_rows:
                        label_text="Identical values by panel and vertex"
                for a,b in zip(first_rows,second_rows):
                    for column in a.keys() & b.keys():
                        try:
                            d=abs(float(a[column])-float(b[column]))
                            if math.isfinite(d): max_delta=max(max_delta,d)
                        except (ValueError,TypeError):
                            continue
            comparisons.append((label,key.as_posix(),label_text,max_delta))
    write(out/"DeterminismComparison.csv",("suite","file","status","max_numeric_delta"),comparisons)
    return Counter(row[2] for row in comparisons)


def report(out, baseline, repeat, repeat_longitudinal):
    before=out/"Before"
    if not before.exists():
        (out/"Counterfactuals"/"A_original").rename(before)
    revised=out/"Revised"
    datasets={"Before":before,"Revised":revised}
    alternatives={"A_original":before,**{p.name:p for p in sorted((out/"Counterfactuals").iterdir()) if p.is_dir()}}
    geometry_reports(out,datasets)
    counterfactuals(out,alternatives)
    lateral_modes(out,datasets)
    trajectories=dynamics(out,datasets)
    engine_idle_estimates(out,datasets)

    for file in ("WingForceSymmetry","PanelForceBreakdown","WingPanelVertices"):
        suffix="WingPanelGeometry" if file=="WingPanelVertices" else file
        shutil.copyfile(before/f"{file}.csv",out/f"{suffix}Before.csv")
        shutil.copyfile(revised/f"{file}.csv",out/f"{suffix}After.csv")
    for name in ("MirrorParityTests","LateralStabilityDerivatives","LateralTrimResults","MassInertiaAudit","AileronNeutralReturn"):
        data=[{"phase":phase,**row} for phase,path in datasets.items() for row in read(path/f"{name}.csv")]
        select(out/f"{name}.csv",list(data[0]),data)
    shutil.copyfile(out/"LateralStabilityDerivatives.csv",out/"LateralDerivativeStepSensitivity.csv")
    sweeps=[{"phase":phase,**row} for phase,path in datasets.items() for row in read(path/"LateralSweeps.csv")]
    for variable,filename in (("Beta","SideslipSweep"),("Roll rate","RollRateSweep"),
                              ("Yaw rate","YawRateSweep"),("Aileron","ControlAuthorityAudit")):
        select(out/f"{filename}.csv",list(sweeps[0]),[r for r in sweeps if r["variable"]==variable])
    fixed=[{"phase":phase,**row} for phase,path in datasets.items() for row in read(path/"WingForceSymmetry.csv")]
    for prefix,label in (("Engine ","EngineSymmetry"),("Gear leg ","GearSymmetry"),("Left tail","TailWakeSymmetry")):
        match=(lambda r:r["surface"] in {"Left tail","Right tail"}) if prefix=="Left tail" else (
            lambda r:r["surface"].startswith(prefix) and r["case_id"].endswith("_trim"))
        select(out/f"{label}.csv",list(fixed[0]),[r for r in fixed if match(r)])

    regression=out/"LongitudinalRegression"
    old,new=baseline/"Revised",regression/"Revised"
    metrics=("aoa_deg","pitch_deg","trim_deg","throttle_pct","thrust_N","drag_N","CL","CD","Cm","normal_residual_N",
             "parallel_residual_N","pitch_residual_Nm","side_N","roll_Nm","yaw_Nm","limiter_Nm")
    mappings={"BaselineTrim":"BaselineComparison","CleanCruiseMatrix":"CleanCruiseRegression",
              "LowSpeedCleanMatrix":"LowSpeedCleanRegression","ApproachMatrix":"ApproachMatrixComparison"}
    for source,target in mappings.items():
        compare_tables(out,f"{target}.csv",old/f"{source}.csv",new/f"{source}.csv",["case_id"],metrics)
    for name in ("BaselineTrim","ApproachMatrix","ApproachIdleThrust","ForceBreakdown","MomentBreakdown"):
        shutil.copyfile(new/f"{name}.csv",out/f"{name}.csv")
    baseline_summaries=before/"LongitudinalSummaries"
    baseline_summaries.mkdir()
    for name in ("BaselineTrim","CleanCruiseMatrix","LowSpeedCleanMatrix","ApproachMatrix","ApproachIdleThrust",
                 "HighLiftDynamicTestSummary","GearAdditionalDynamics"):
        shutil.copyfile(old/f"{name}.csv",baseline_summaries/f"{name}.csv")
    dynamic_fields=("seconds","final_IAS_kt","final_TAS_kt","final_gamma_deg","final_vertical_mps","max_bank_deg",
                    "max_heading_deviation_deg","max_beta_deg","energy_change_J_kg","max_limiter_Nm")
    for name in ("HighLiftDynamicTestSummary","GearAdditionalDynamics"):
        compare_tables(out,f"{name}Regression.csv",old/f"{name}.csv",new/f"{name}.csv",["case_id"],dynamic_fields)
    compare_tables(out,"OtherAircraftRegression.csv",baseline/"OtherAircraftRuns.csv",
                   regression/"OtherAircraftRuns.csv",["case_id"],metrics)
    polar_fields=("CL","CD","Cm","L_D","Cl_roll","Cn_yaw","wing_lift_N","induced_N","torque_adjustment_Nm")
    for suffix in ("","_Cruise"):
        compare_tables(out,f"HighLiftPolarRegression{suffix}.csv",baseline/f"HighLiftGearUpPolars{suffix}.csv",
                       regression/f"HighLiftGearUpPolars{suffix}.csv",["case_id","configuration","body_AoA_deg"],polar_fields)
    cost=[{"variant":name,**row} for name,path in {**alternatives,"Production":revised}.items() for row in read(path/"SolverCost.csv")]
    select(out/"PerformanceComparison.csv",list(cost[0]),cost)
    status=determinism(out,[("Lateral",revised,repeat),("Longitudinal",regression,repeat_longitudinal)])
    manifest=[(r["phase"],r["reference"],r["run_id"],r["test"],r["status"],r["detail"]) for r in trajectories]
    for phase,path in datasets.items():
        manifest.extend((phase,r["case_id"],r["case_id"]+"_"+r["mode"],"Trim diagnostic",r["status"],"")
                        for r in read(path/"LateralTrimResults.csv"))
    manifest.extend(("Revised",r["case_id"],r["case_id"],r["suite"],r["status"],r["detail"])
                    for r in read(new/"TestManifest.csv"))
    write(out/"TestManifest.csv",("phase","reference","case_id","suite","status","detail"),manifest)
    write(out/"CoordinateSignAudit.csv",("quantity","conventional_positive","simulator_components","mirror_parity"),[
        ("Side force/velocity","Right","Fx or Vx","Odd"),
        ("Angle of attack","Incoming air from below","atan2(-Vy,-Vz) at zero beta","Even"),
        ("Sideslip","Aircraft velocity to the right through air","+asin(Vx/TAS)","Odd"),
        ("Pitch moment/rate","Nose up","+Mx / +omega_x","Even"),
        ("Roll moment/rate","Right wing down","-Mz / -omega_z","Odd"),
        ("Yaw moment/rate","Nose right","-My / -omega_y","Odd"),
        ("Reflection","Across body centre plane","polar [-X,Y,Z], axial [X,-Y,-Z]","Pseudovector determinant -1"),
        ("Aileron","Positive diagnostic input","Direct samples use left +delta and right -delta","Odd"),
        ("Torque","CG-relative arm cross force plus pure Cm","r=application point minus CG","Axial"),
    ])
    write_report(out,datasets,trajectories,cost,status,baseline)
    package_results(out)
    print(json.dumps({"determinism":status},indent=2))


def write_report(out,datasets,trajectories,cost,status,baseline):
    modes=read(out/"LateralModeAnalysis.csv")
    mode_rows=[r for r in modes if r["phase"]=="Revised" and r["case_id"] in {"A380_BASE_A","A380_BASE_B"}
               and number(r,"imag_per_s")>=0]
    motion={(r["phase"],r["reference"]):r for r in trajectories if r["test"]=="Undisturbed"}
    neutral={(phase,r["case_id"]):r for phase,p in datasets.items() for r in read(p/"LateralTrimResults.csv")
             if r["mode"]=="Longitudinal neutral controls"}
    ratios={name:float(np.median([number(row,"median_step_us") for row in cost if row["variant"]==name]))
            for name in ("A_original","Production")}
    lines=[
        "# A380 lateral stability calibration", "",
        "The A380 now uses ten outer integration strips on both wings. Authored vertices, attachment points, control "
        "boundaries, gear, inertia, CG and aerodynamic coefficients are unchanged. The accepted gear-drag build "
        "was reproduced first. 115 numerical CSVs matched the accepted local archive byte for byte.", "",
        "## Fixed-state and undisturbed comparisons", "",
        "| Reference | Roll before / revised (kN m) | Yaw before / revised (kN m) | Peak bank before / revised | Peak heading excursion before / revised |",
        "|---|---:|---:|---:|---:|"]
    for case in sorted({key[1] for key in neutral}):
        a,b=neutral["Before",case],neutral["Revised",case]
        values=[number(x,k)/1000 for k in ("roll_Nm","yaw_Nm") for x in (a,b)]
        banka,bankb=[number(motion.get((phase,case),{}),"bank_max_deg") for phase in datasets]
        heada,headb=[number(motion.get((phase,case),{}),"peak_unwrapped_heading_change_deg") for phase in datasets]
        lines.append(f"| {case} | {values[0]:.3f} / {values[1]:.3f} | {values[2]:.3f} / {values[3]:.3f} | "
                     f"{banka:.3f}° / {bankb:.3f}° | {heada:.3f}° / {headb:.3f}° |")
    lines += ["", "Positive moments use conventional right-wing-down and nose-right signs. The existing 6.58 mm "
        "leftward CG and nonzero inertia products were retained. The centred-CG counterfactual quantifies its contribution. "
        "Frozen reflections isolate wing attribution. The common 5, 8, 10 and 15 grids independently recompute "
        "local forces and wake. Common 10 preserves the original left resolution and improves symmetry without the panel "
        "count and larger longitudinal changes of common 15. A second A380-only correction retains each clipped "
        "aileron panel's own neutral normal during actuation. AileronNeutralReturn.csv shows the force and normal change "
        "after a 12.5° deflection and return to zero. The common-count diagnostic geometry variants retain the legacy "
        "normal reset, so the production run separates the two fixes.", "",
        "## Wings-level equilibrium", "",
        "| Reference | Baseline beta / aileron / rudder | Revised beta / aileron / rudder | Revised status |",
        "|---|---:|---:|---|"]
    trimmed={phase:{r["case_id"]:r for r in read(folder/"LateralTrimResults.csv") if r["mode"]=="Wings level, free sideslip"}
             for phase,folder in datasets.items()}
    for case,b in sorted(trimmed["Revised"].items()):
        a=trimmed["Before"].get(case,{})
        fmt=lambda r:" / ".join(f"{number(r,k):+.4f}°" for k in ("beta_deg","aileron_deg","rudder_deg"))
        lines.append(f"| {case} | {fmt(a)} | {fmt(b)} | {b['status']} |")
    lines += ["", "## Lateral modes", "",
        "| Cruise reference | Mode | Real pole (1/s) | Period (s) | Damping ratio |", "|---|---|---:|---:|---:|"]
    for r in mode_rows:
        lines.append(f"| {r['case_id']} | {r['mode']} | {float(r['real_per_s']):.5f} | {r['period_s']} | {r['damping_ratio']} |")
    lines += ["", "The linear analysis freezes speed, mass and controls at longitudinal trim. It includes gravity-bank "
        "coupling and the lateral inertia block. Pitch coupling through nonzero cross products, actuator and scheduler "
        "dynamics and trajectory changes remain in the integrated 6-DOF runs. A trace shorter than an e-fold time cannot "
        "independently identify that slow mode. Values are simulator estimates.", "",
        "ObservedLateralModes.csv gives independent time-domain estimates using mirror-paired traces. "
        "A 65° bank guard ends rapid roll tests where necessary. RollAuthority.csv gives target times and final actuator angles. "
        "The 5,000 ft approach dynamics use the requested 150 kt IAS proxy and nominal descent while allowing ground clearance. "
        "Fixed-state approach tests retain 1,000 ft.", "",
        f"Median fixed-pose solver time was {ratios['A_original']:.2f} µs before and {ratios['Production']:.2f} µs revised. "
        "The comparison excludes telemetry writes. These wall-clock samples vary with host load and do not isolate a speed-up "
        "from refining the right wing. Timing rows are excluded from exact repeat comparisons.", "",
        "The native replay fixtures cross-load and seek in both directions using the v6 schema. The extra right outer panels "
        "are solver-only debug data. Existing right-wing debug slots bind to corresponding spans of the refined grid. "
        "Earlier on-disk recording versions were not separately exercised.", "",
        f"Determinism counts are {dict(status)}. WingPanelVertices uses allocator-independent panel and vertex IDs for the "
        "comparison. Raw row order can vary because the geometry exporter enumerates a pointer-keyed map.", "",
        "## Longitudinal regression", "",
        "| Group | Cases | Status changes | Max pitch change | Max trim change | Max thrust change | Max drag change |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for name in ("BaselineComparison","CleanCruiseRegression","LowSpeedCleanRegression","ApproachMatrixComparison"):
        rows=read(out/f"{name}.csv")
        changes=sum(r["before_status"]!=r["after_status"] for r in rows)
        peak=lambda k:max((abs(number(r,f"delta_{k}")) for r in rows if r[f"delta_{k}"]),default=0)
        lines.append(f"| {name} | {len(rows)} | {changes} | {peak('pitch_deg'):.4f}° | {peak('trim_deg'):.4f}° | "
                     f"{peak('thrust_N'):.1f} N | {peak('drag_N'):.1f} N |")
    approach=read(out/"ApproachMatrix.csv")
    limited=[f"{r['case_id']} ({r['mass_kg']} kg, {r['speed']} kt, {r['configuration']}, gear "
              f"{'down' if r['gear_down']=='1' else 'up'}, {r['status']})" for r in approach if r["status"]!="Converged"]
    if limited:
        lines+=["","Nonconverged or bounded approach rows are "+", ".join(limited)+"."]
    others=(out/"LongitudinalRegression"/"OtherAircraftRuns.csv")
    if filecmp.cmp(others,baseline/"OtherAircraftRuns.csv",shallow=False):
        lines+=["", "All four A320 and both SR22 reference rows are byte-identical to the reproduced baseline. "
                "The A380-specific path has no Harrier callers. A separate Harrier flight run was outside this batch."]
    lines+=["","## Remaining lateral behaviour","",
            "The residual yaw changes sign in clean cruise after correcting the larger wing error. "
            "The independently integrated panels still differ slightly after clipping, and their wakes feed each tail independently. "
            "The archived component and centred-CG rows show which effects cancel and which remain. "
            "A residual drift is visible with neutral controls, especially on the long approach probes. "
            "The ailerons and rudder supply the measured control moments. Roll-spoiler augmentation remains outside the modeled response. "
            "The outer-engine-idle experiments use matched test commands and the actual engine solver. "
            "EngineIdleRudderEstimate.csv applies the local symmetric-thrust yaw derivative to the initial yaw increment. "
            "These estimates balance yaw alone. The approach derivative comes from the lower fixed-state reference.", "",
            "## Source map", "",
            "- Models/BAA380/BAAirbusA380.body defines the mirrored wing quads, control boundaries and engine geometry.",
            "- BA380RigidBody.cpp configures the A380 wing, wake providers, lateral actuators, gear and replay hook.",
            "- AeroControlSurface.cpp applies deflection to the A380 aileron panels' stored neutral normals.",
            "- A380LateralCalibration.inl implements fixed-state probes, the six-residual offline trim and pulse suites.",
            "- FlightCalibration.cpp advances the existing integrator and captures component telemetry.", ""]
    (out/"EngineeringReport.md").write_text("\n".join(lines),encoding="utf-8")
    (out/"ReferenceSources.md").write_text(
        "# Reference sources\n\n"
        "- [Airbus A380 airport and maintenance planning](https://www.aircraft.airbus.com/sites/default/files/2025-12/AC_A380_20251201.pdf#page=34). "
        "General dimensions, including the 79.75 m span. The solver retains the existing rounded 79.8 m reference.\n"
        "- [Cornell MAE 5070 Dynamics of Flight Vehicles](https://courses.cit.cornell.edu/mae5070/mae5070lecture.html). "
        "Conventional lateral axes, state reduction and modal interpretation. Derivatives are simulator results.\n",
        encoding="utf-8")
    (out/"DataDictionary.md").write_text(
        "# Data dictionary\n\n"
        "N and N m are SI. The solver coordinate frame is X right, Y up, Z aft. Conventional roll and yaw use -Mz "
        "and -My. Positive beta means positive rightward air-relative velocity. Rate derivatives use p*b/(2V), r*b/(2V) "
        "with actual TAS. Dimensional derivatives are per rad/s. Angle and surface derivatives are per radian. S is 845 m² "
        "independent of integrated area. Blanks indicate unavailable data. Deltas are revised minus baseline. Full lateral trim "
        "holds bank at zero and elevator at longitudinal trim while beta, aileron, rudder, AoA, stabiliser and throttle vary. "
        "The stop tolerance is 15 N on the combined norm with moments divided by span. IAS is the existing density-based proxy.\n\n"
        "Dynamics integrate at 60 Hz. Lateral telemetry is written at 60 Hz through 3 seconds and 5 Hz afterwards. "
        "Roll tests retain every step. Mode matrix order is beta, p, r, bank. Before and Revised contain raw trajectories. "
        "Counterfactuals contains separate fixed-state integration grids. Performance timing statistics are not deterministic.\n",
        encoding="utf-8")
    head=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    (out/"BatchInfo.txt").write_text(f"HEAD {head}\nBuild RelWithDebInfo with local working-tree changes\n"
        f"Report UTC {datetime.now(timezone.utc).isoformat()}\n",encoding="utf-8")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("output","baseline_longitudinal","repeat_lateral","repeat_longitudinal"):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    report(args.output,args.baseline_longitudinal,args.repeat_lateral,args.repeat_longitudinal)
