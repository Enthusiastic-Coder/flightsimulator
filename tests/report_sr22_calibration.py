"""Compare the SR22 engineering runs with the accepted archives and verify two local ZIPs."""

import argparse
from collections import Counter, defaultdict
import csv
import filecmp
import io
import json
import math
from pathlib import Path
import subprocess
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from report_airbus_spoiler_calibration import exact_comparison, verified_archive
from report_aerodynamic_validation import number, read, write


ORIGINAL = "AerodynamicCalibration_20261227_141215_278.zip"
AIRBUS = "AirbusSpoilerScheduling_20261227_231520_205.zip"
AREA = 144.9 * .09290304
SPAN = 11.67
KNOT = .514444
TIMING = {"SolverCost.csv", "PerformanceComparison.csv", "SpoilerEvaluationCost.csv"}


def csv_rows(data):
    return list(csv.DictReader(io.StringIO(data.decode("utf-8-sig")), restval=""))


def compare(data, path):
    if path.read_bytes() == data:
        return "Byte identical", 0, 0
    before, after = csv_rows(data), read(path)
    if len(before) == len(after) and before and before[0].keys() == after[0].keys():
        key = lambda row: tuple(row.values())
        if sorted(before, key=key) == sorted(after, key=key):
            return "Identical reordered", 0, 0
    return exact_comparison(before, after)


def check_regressions(out):
    rows = []
    with ZipFile(out.parent / ORIGINAL) as archive:
        for name in ("BaselineTrim", "ApproachMatrix", "RollAuthority", "DynamicTestSummary", "AerodynamicSweeps"):
            member = f"SR22/{name}.csv"
            rows.append(("Historical SR22", member, *compare(archive.read(member), out / "Before" / member)))
    root = out / "AirbusRegression"
    with ZipFile(out.parent / AIRBUS) as archive:
        members = set(archive.namelist())
        for folder, prefix in (("Scheduling", "Run"), ("FinalScheduling", "Run"), ("A320-Longitudinal", "A320-Longitudinal"),
                               ("A380-Longitudinal", "A380-Longitudinal"), ("A320-Lateral", "A320-Lateral"),
                               ("A380-Lateral", "A380-Lateral"), ("Spoiler-Aerodynamics", "Spoiler-Aerodynamics")):
            for path in sorted((root / folder).rglob("*.csv")):
                name = f"{prefix}/{path.relative_to(root / folder).as_posix()}"
                if name not in members or path.name in TIMING:
                    continue
                old=archive.read(name)
                if path.name in {"OtherAircraftRuns.csv","OtherAircraftNeutralGeometry.csv","Engines.csv",
                                  "ForceBreakdown.csv","MomentBreakdown.csv","Summary.csv","TestManifest.csv",
                                  "DiagnosticManifest.csv"}:
                    previous,current=csv_rows(old),read(path)
                    def sr22(r):
                        return any(str(r.get(key,"")).startswith("SR22") for key in ("aircraft","case_id","airframe"))
                    if any(sr22(r) for r in previous+current):
                        unchanged=exact_comparison([r for r in previous if not sr22(r)],[r for r in current if not sr22(r)])
                        changed=exact_comparison([r for r in previous if sr22(r)],[r for r in current if sr22(r)])
                        rows.append(("Airbus and Harrier rows",f"{folder}/{name}",*unchanged))
                        rows.append(("SR22 intended change",f"{folder}/{name}",*changed))
                        continue
                rows.append(("Airbus accepted",f"{folder}/{name}",*compare(old,path)))
    write(out / "OtherAircraftRegression.csv",("source","file","status","changed_fields","max_numeric_delta"),rows)
    return rows


def check_determinism(out):
    def csv_files(directory):
        return {p.relative_to(directory):p for p in directory.rglob("*.csv") if p.name not in TIMING}

    first, second = csv_files(out/"Revised"), csv_files(out/"Repeat")
    rows=[]
    for name in sorted(first.keys()|second.keys()):
        if name not in first or name not in second:
            result=("Missing",0,0)
        elif filecmp.cmp(first[name],second[name],shallow=False):
            result=("Byte identical",0,0)
        else:
            result=compare(first[name].read_bytes(),second[name])
        rows.append((name.as_posix(),*result))
    write(out/"DeterminismComparison.csv",("file","status","changed_fields","max_numeric_delta"),rows)
    return rows


def compare_case_tables(out):
    def fields(table):
        before = {r["case_id"]:r for r in read(out/"Before/SR22"/f"{table}.csv")}
        after = {r["case_id"]:r for r in read(out/"Revised/SR22"/f"{table}.csv")}
        return [(case,before.get(case,{}),after.get(case,{})) for case in sorted(before.keys() | after.keys())]

    for table,name,keys in (
            ("BaselineTrim","BaselineComparison",("status","mass_kg","speed","aoa_deg","trim_deg","elevator_deg",
                                                  "throttle_pct","thrust_N","lift_N","drag_N","CL","CD","Cm","gear_N")),
            ("ApproachMatrix","ApproachMatrixComparison",("status","mass_kg","speed","configuration","aoa_deg","trim_deg",
                                                        "elevator_deg","throttle_pct","thrust_N","drag_N","gear_N","CL","CD","Cm")),
            ("RollAuthority","RollAuthorityComparison",("status","left_target_deg","right_target_deg","peak_roll_rad_s",
                                                      "max_bank_deg","max_beta_deg","max_heading_deviation_deg","max_limiter_Nm"))):
        pairs=fields(table)
        write(out/f"{name}.csv",("case_id",*(f"{stage}_{key}" for stage in ("before","after") for key in keys)),
              [(case,*(row.get(key,"") for row in (old,new) for key in keys)) for case,old,new in pairs])


def derive_geometry(out):
    rows=read(out/"Revised/WingPanelGeometry.csv")
    groups=defaultdict(dict)
    for row in rows:
        groups[row["surface"]].setdefault(row["panel"],[]).append(row)
    result=[]
    for surface,panels in groups.items():
        top=[r[0] for r in panels.values()]
        vertices=[r for panel in panels.values() for r in panel]
        area=sum(number(r,"area_m2") for r in top)
        area_xz=sum(number(r,"projected_area_m2") for r in top)
        weighted_centre=[sum(number(r,"area_m2")*number(r,f"force_{axis}_m") for r in top)/area for axis in "xyz"]
        semispan=max(abs(number(r,"x_m")) for r in vertices)
        incidence=sum(number(r,"area_m2")*math.degrees(math.atan2(-number(r,"normal_z"),number(r,"normal_y"))) for r in top)/area
        result.append((surface,len(top),area,area_xz,semispan,incidence,*(weighted_centre),
                       sum(number(r,"control_area_m2") for r in top)))
    write(out/"AircraftGeometryAudit.csv",("surface","panels","area_m2","projected_area_m2","max_abs_x_m",
          "mean_incidence_deg","load_centre_x_m","load_centre_y_m","load_centre_z_m","control_coverage_m2"),result)
    write(out/"MassInertiaAudit.csv",("mass_basis_kg","CG_X_m","CG_Y_m","CG_Z_m","Ixx_kgm2","Iyy_kgm2","Izz_kgm2",
          "Ixy_kgm2","Ixz_kgm2","Iyz_kgm2","positive_definite","load_dependence"),
          [(1400,0,1,-1.45,3000,4650,1800,0,0,0,True,"Fixed tensor; no fuel or payload model")])
    body=Path("Models/SR22/SR22.body").read_text(encoding="utf-8-sig")
    authored=[line.split("//")[0].strip() for line in body.splitlines()]
    tokens=[line for line in authored if line]
    surface=""
    authored_rows=[]
    for i,token in enumerate(tokens):
        if token=="beginAeroFG":
            surface=tokens[i+1].split(":")[0]
        elif token in {"setSection","addControlSurface"}:
            points=np.array([list(map(float,line.split())) for line in tokens[i+1:i+5]])
            a,b,c,d=points
            normal1=np.cross(b-a,c-a)
            normal2=np.cross(c-a,d-a)
            area=.5*(np.linalg.norm(normal1)+np.linalg.norm(normal2))
            projected=.5*(abs(normal1[1])+abs(normal2[1]))
            outboard=points[:2] if abs(a[0])>abs(b[0]) else points[[1,0]]
            tips=points[[0,3]] if abs(a[0])>abs(b[0]) else points[[1,2]]
            roots=points[[1,2]] if abs(a[0])>abs(b[0]) else points[[0,3]]
            root_chord,tip_chord=map(np.linalg.norm,(roots[0]-roots[1],tips[0]-tips[1]))
            delta=tips[0]+.75*(tips[1]-tips[0])-roots[0]-.75*(roots[1]-roots[0])
            horizontal=abs(delta[0])
            authored_rows.append((surface,token,area,projected,max(abs(points[:,0]))-min(abs(points[:,0])),
                                  root_chord,tip_chord,tip_chord/root_chord,
                                  math.degrees(math.atan2(delta[1],horizontal)) if horizontal else "",
                                  math.degrees(math.atan2(delta[2],horizontal)) if horizontal else "",
                                  *outboard[0],*outboard[1]))
    write(out/"WingCoverageAudit.csv",("authored_surface","boundary","area_m2","horizontal_projection_m2","semispan_delta_m",
          "root_chord_m","tip_chord_m","taper","quarter_chord_dihedral_deg","quarter_chord_sweep_deg",
          "outer_x_m","outer_y_m","outer_z_m","inner_x_m","inner_y_m","inner_z_m"),authored_rows)
    visual=[]
    for path in sorted(Path("Models/SR22").glob("*.obj")):
        groups=set()
        with path.open(encoding="utf-8",errors="replace") as stream:
            for line in stream:
                if line.startswith("g "):
                    groups.update(line.split()[1:])
        visual.append((path.name,*[group in groups for group in ("SR22_Propeller","AileroL","AileroR","ElevL","ElevR",
                                                                 "FlapL","FlapR","Rudder")]))
    write(out/"PropellerGeometryAudit.csv",("mesh_lod","prop_group","aileron_left","aileron_right","elevator_left",
          "elevator_right","flaps_left","flaps_right","rudder"),visual)
    return result


def polar_tables(out):
    polarity=defaultdict(dict)
    polars=read(out/"Revised/SR22PolarSweeps.csv")
    for row in polars:
        if row["status"]!="Evaluated":
            continue
        polarity[row["model"], row["flow"],number(row,"flap_deg"),number(row,"IAS_proxy_kt")][number(row,"body_AoA_deg")]=row
    peaks=[]
    difference=[]
    for (model,flow,flap,ias),data in sorted(polarity.items()):
        peak=max(data.values(), key=lambda r:number(r,"CL"))
        cl=number(peak,"CL")
        for mass in (1250,1400,1600):
            stall=math.sqrt(2*mass*9.80665/(1.225*AREA*cl))/KNOT
            peaks.append((model,flow,mass,flap,ias,cl,number(peak,"body_AoA_deg"),stall))
        if model!="Revised":
            continue
        before=polarity["Legacy force path",flow,flap,ias]
        for angle,new in sorted(data.items()):
            if angle not in before:
                continue
            old=before[angle]
            values=[(number(old,k),number(new,k),number(new,k)-number(old,k))
                    for k in ("CL","CD","Cm","profile_N","induced_N","gear_N","prop_N")]
            difference.append((flow,flap,ias,angle,*[v for group in values for v in group]))
    write(out/"StallSpeedEstimates.csv",("model","flow","mass_kg","flap_deg","sweep_IAS_proxy_kt","peak_CL","peak_AoA_deg",
          "equivalent_speed_at_peak_kt"),peaks)
    columns=("flow","flap_deg","IAS_proxy_kt","AoA_deg",*(f"{p}_{k}" for k in ("CL","CD","Cm","profile_N",
               "induced_N","gear_N","prop_N") for p in ("legacy","revised","delta")))
    write(out/"CleanPolarComparison.csv",columns,[r for r in difference if r[1]==0])
    write(out/"HighLiftPolarComparison.csv",columns,[r for r in difference if r[1]>0])


def flight_modes(out):
    groups=defaultdict(dict)
    for r in read(out/"Revised/SR22NormalisedDerivatives.csv"):
        if r["status"]=="Evaluated" and number(r,"step")==.5:
            groups[r["case"],r["condition"]][r["variable"]]=r
    lateral=[]
    longitudinal=[]
    def poles(target,case,condition,matrix,axis):
        values=sorted(np.linalg.eigvals(matrix),key=lambda x:(abs(x.imag),x.real))
        real=[p for p in values if abs(p.imag)<1e-7]
        oscillatory=[p for p in values if p.imag>1e-7]
        for pole in [*real,*oscillatory]:
            label="Unclassified"
            if axis=="Lateral" and len(real)==2 and pole in real:
                label="Roll subsidence" if pole==max(real,key=lambda x:abs(x.real)) else "Spiral"
            if axis=="Lateral" and len(oscillatory)==1 and pole in oscillatory:
                label="Dutch roll"
            if axis=="Longitudinal" and len(oscillatory)==2 and pole in oscillatory:
                label="Short period" if pole==max(oscillatory,key=lambda x:x.imag) else "Phugoid"
            magnitude=abs(pole)
            target.append((case,condition,label,pole.real,pole.imag,magnitude,-pole.real/magnitude if magnitude else "",
                           2*math.pi/pole.imag if pole.imag>1e-7 else "",
                           1/abs(pole.real) if abs(pole.real)>1e-7 else "",
                           math.log(2)/pole.real if pole.real>1e-7 else ""))

    for (case,condition),data in groups.items():
        reference=next(iter(data.values()))
        speed=number(reference,"TAS_mps")
        mass=number(reference,"mass_kg")
        alpha,theta=map(math.radians,(number(reference,"alpha_deg"),number(reference,"pitch_deg")))
        gamma=theta-alpha
        if all(k in data for k in ("Sideslip","Roll rate","Yaw rate")):
            m=np.zeros((4,4))
            vectors=[data[k] for k in ("Sideslip","Roll rate","Yaw rate")]
            m[0,:3]=[number(x,"dY_N")/(mass*speed) for x in vectors]
            m[0,1:]+=[math.sin(alpha),-math.cos(alpha),9.80665*math.cos(theta)/speed]
            m[1,:3]=[number(x,"dL_Nm")/1800 for x in vectors]
            m[2,:3]=[number(x,"dN_Nm")/4650 for x in vectors]
            m[3,1:3]=[1,math.tan(theta)]
            poles(lateral,case,condition,m,"Lateral")
        if all(k in data for k in ("Speed","AoA","Pitch rate")):
            m=np.zeros((4,4))
            vectors=[data[k] for k in ("Speed","AoA","Pitch rate")]
            m[0,:3]=[number(x,"dAlong_N")/mass for x in vectors]
            m[0,1]+=9.80665*math.cos(gamma)
            m[0,3]=-9.80665*math.cos(gamma)
            m[1,:3]=[-number(x,"dNormal_N")/(mass*speed) for x in vectors]
            m[1,1]+=9.80665*math.sin(gamma)/speed
            m[1,2]+=1.
            m[1,3]=-9.80665*math.sin(gamma)/speed
            m[2,:3]=[number(x,"dPitch_Nm")/3000 for x in vectors]
            m[3,2]=1
            poles(longitudinal,case,condition,m,"Longitudinal")
    header=("case","condition","mode","real_per_s","imag_per_s","natural_rad_s","damping_ratio","period_s","time_constant_s",
            "doubling_s")
    write(out/"LateralModeAnalysis.csv",header,lateral)
    write(out/"LongitudinalModeAnalysis.csv",header,longitudinal)


def parameters(out):
    groups={
        "AircraftVariantAudit":("IO-550-N normally aspirated","3600 lb project mass basis","0/16/32° authored travel",
                               "Mixed early control geometry and project mass; no certified serial designation"),
        "EngineParameters":("310 hp/2700 rpm","Density-ratio normalized shaft power","0.32 s throttle response",
                            "No manifold pressure, mixture or fuel-flow simulation"),
        "PropellerModelParameters":("78 in / three blades","Eight radial elements","15–42° at 75% radius",
                                   "12°/s governor; 3.8 kg m²; 16 N·m + .22 Ω windmill resistance"),
        "ManualTrimParameters":("17° up / 10.5° down","3°/s","Elevator spring-neutral equivalent","Bracket left / right"),
        "CleanAerodynamicParameters":("13.46165 m² reference area","11.67 m span",".745 Oswald efficiency",
                                     "Generated source inverted once at reference AR; native induced drag, no wing PG"),
        "FlapModelParameters":("0/16/32°","4°/s","0.927–3.584 m span each side",
                               "1.55 times covered source increment; -.045 full local incremental Cm"),
        "FixedGearDragParameters":("0.024 m² nose","0.028 m² each main","0.080 m² total",
                                   "Fairing-inclusive effective areas; wheel-centre force points"),
        "DragAllocation":("Wing/tail profile from sectional data","Induced drag in native solver","0.078 m² residual airframe",
                          "Propeller drag is signed axial thrust; gear areas separate"),
    }
    for name,values in groups.items():
        write(out/f"{name}.csv",("parameter_1","parameter_2","parameter_3","notes"),[values])


def supplemental(out):
    primary=out/"Revised"
    samples=read(primary/"PropellerFixedStateTests.csv")
    power=[]
    for r in samples:
        omega=number(r,"rpm")*math.pi/30
        calculated=number(r,"shaft_torque_Nm")*omega
        rotor=calculated-number(r,"mechanical_loss_Nm")*omega-number(r,"absorbed_W")
        power.append((r["mode"],r["altitude_ft"],r["TAS_kt"],r["throttle_pct"],number(r,"shaft_W"),
                      calculated,number(r,"shaft_W")-calculated,rotor,number(r,"turbine_dissipation_W")))
    write(out/"PropellerPowerBalance.csv",("mode","altitude_ft","TAS_kt","throttle_pct","shaft_W","torque_times_omega_W",
          "shaft_identity_residual_W","shaft_minus_losses_minus_prop_W","absorbed_minus_useful_W"),power)
    observed=[]
    for phase in ("Before","Revised"):
        for path in sorted((out/phase/"SR22").glob("*_Undisturbed.csv")):
            rows=read(path)
            if len(rows)<3:
                continue
            for label,column in (("Pitch","pitch_deg"),("Airspeed","IAS_proxy_kt"),("Bank","bank_deg")):
                trace=[(number(r,"time_s"),number(r,column)) for r in rows]
                peaks=[]
                for a,b,c in zip(trace,trace[1:],trace[2:]):
                    if b[1]>a[1] and b[1]>=c[1] and (not peaks or b[0]-peaks[-1]>=2):
                        peaks.append(b[0])
                observed.append((phase,path.stem,label,trace[-1][0],trace[0][1],trace[-1][1],
                                 max(v for _,v in trace)-min(v for _,v in trace),
                                 len(peaks),(peaks[-1]-peaks[0])/(len(peaks)-1) if len(peaks)>=3 else ""))
    write(out/"ObservedFlightModes.csv",("phase","trajectory","channel","seconds","initial","final","peak_to_peak",
          "observed_local_maxima","mean_peak_interval_s_when_three_or_more"),observed)
    manifests=[]
    for name in ("SR22DynamicSummary","PropellerFixedStateTests","CorrectionStageComparison",
                 "ClimbGlidePerformance","ControlSurfaceNeutralReturn","CruiseControlPulseSummary",
                 "ApproachControlPulseSummary","SR22ReplayCompatibility"):
        for r in read(primary/f"{name}.csv"):
            label=r.get("case_id",r.get("case",r.get("mode","Replay fixture")))
            detail=" ".join(r.get(k,"") for k in ("mode","axis","altitude_ft","TAS_kt","IAS_proxy_kt","throttle_pct","stage"))
            manifests.append((name,label,detail.strip(),r["status"]))
    for r in read(primary/"TestManifest.csv"):
        manifests.append((r["suite"],r["case_id"],r["detail"],r["status"]))
    write(out/"TestManifest.csv",("suite","case","detail","status"),manifests)


def report(out, regressions, determinism, geometry):
    before=read(out/"Before/SR22/BaselineTrim.csv")
    after={r["case_id"]:r for r in read(out/"Revised/SR22/BaselineTrim.csv")}
    old_roll=read(out/"Before/SR22/RollAuthority.csv")
    new_roll={r["case_id"]:r for r in read(out/"Revised/SR22/RollAuthority.csv")}
    old_matrix=Counter(r["status"] for r in read(out/"Before/SR22/ApproachMatrix.csv"))
    matrix=Counter(r["status"] for r in read(out/"Revised/SR22/ApproachMatrix.csv"))
    static=read(out/"Revised/PropellerFixedStateTests.csv")
    dyn=Counter(r["status"] for r in read(out/"Revised/SR22DynamicSummary.csv"))
    neutral=Counter(r["status"] for r in read(out/"Revised/ControlSurfaceNeutralReturn.csv"))
    match=Counter(r[2] for r in regressions if r[0]!="SR22 intended change")
    deterministic=Counter(r[1] for r in determinism)
    lines=[
        "# Cirrus SR22 aerodynamic, propeller and manual-trim calibration","",
        "The simulator represents a normally aspirated IO-550-N SR22 with the prepared 78-inch three-blade propeller, "
        "144.9 ft² reference wing and 11.67 m span. It keeps the authored 0/16/32° flap detents and historical 3,600 lb "
        "simulation reference. The sources cover different serial ranges. The earlier 32° geometry and the project mass "
        "should be treated as a mixed simulator baseline rather than an identified aircraft serial. The adjacent "
        "13772-004 performance tables provide useful comparison data at comparable masses. The prepared model has no "
        "fuel or payload mass-distribution system.","",
        "## Model changes","",
        "- The original shared control path reset a deflected panel to its parent normal and added a rigid hinge rotation "
        "on top of the weighted boundary rotation. SR22 controls now preserve each panel's neutral normal and use the "
        "weighted hinge once for roll and yaw. The tail elevator instead uses a single plain-flap camber response, "
        "with thin-airfoil effectiveness from the authored hinge station. The earlier serial-range limits are "
        "±12.5° aileron, +25° nose-up / −15° nose-down elevator "
        "and ±20° rudder. The mouse curve and 80°/s actuators are retained.",
        "- The prepared wing inputs were generated from a finite-wing reference and inverted for the solver, not measured "
        "section data. The revised wing recovers that incompressible finite-wing CL once and uses section profile CD "
        "without the legacy compressibility factor. Native induced drag still follows the final local CL.",
        "- Flap increments apply around the authored flap span, using actual continuous travel. The prepared whole-wing "
        "increment is redistributed with partial compensation for the affected span. Existing local lift and moment "
        "arms remain in use. A provisional nose-down flap couple represents added aft loading.",
        "- Gear drag is q × 0.080 m² split among existing wheel geometry. Separate q × 0.078 m² residual body drag covers "
        "fuselage, cooling and other unmodelled losses. These are provisional drag allocations, not measured component data. "
        "The residual includes a wetted-surface skin-friction estimate and a form/cooling allowance. The initial "
        "0.135 m² candidate consumed excessive cruise power against the POH comparison, so the final model uses "
        "the smaller physically plausible residual. The additional drag and its force points are independent of "
        "the original wheel-contact calculation.",
        "- Blade strips calculate signed thrust and resistive shaft torque from local inflow, lift and profile drag. "
        "Powered and windmill states share the same equations. Shaft power is Q × Ω; propeller power is the signed "
        "aerodynamic torque × Ω. Aerodynamic drag at power-off is the negative axial thrust from the same blade model. "
        "The rate-limited pitch governor works against rotor inertia, and the force generator applies the single housing "
        "reaction in body +Z for forward-running shaft torque. The normal engine case does not deduct friction twice.",
        "- Axial propwash applies only inside a contracting disk footprint. The wings' separate induced velocities "
        "feed their corresponding tail sides. The model does not include wake swirl, P-factor or a gyroscopic couple. "
        "The estimated rotor inertia is used for shaft acceleration only. The provisional governor remains available "
        "with the crankshaft windmilling above 500 rpm. The locked rotor is a diagnostic case.",
        "- Brackets set a rate-limited elevator-neutral bias, an approximation to the electric spring cartridge in the POH. "
        "Full trim travel is bounded separately from aerodynamic elevator travel. Mouse disengagement holds the manual "
        "setting. Applying a supported calibration solution sets trim and leaves pilot pitch at neutral. Historical "
        "sustained-elevator solutions are retained in CorrectionStageComparison.csv. Native v6 retains RPM, propeller "
        "phase and surface positions; manual trim and blade pitch are unavailable in existing BINs.","",
        "The inertia tensor is the original authored diagonal (3000, 4650, 1800) kg m² at the 1400 kg basis, positive "
        "definite with zero products. It is held fixed across test masses because the repository has no validated mass "
        "distribution. Changes in roll response come from corrected hinge behavior and documented surface travel.","",
        "CorrectionStageComparison.csv progresses from hinge corrections (0), to clean wing and elevator flow (1), "
        "localized flaps and parasite drag (2), the coupled power, propeller and governor model (3), and wake (4–5). "
        "The final stage compares neutral-pilot manual trim with held elevator. Original values are in Before. The "
        "unsuccessful first candidate is retained separately in InitialCandidateStageComparison.csv.","",
        "## Historical reference conditions","",
        "| Case | Before AoA / elevator (°) | Revised AoA / manual trim (°) | Before / revised thrust (N) | Revised status |",
        "|---|---:|---:|---:|---|",
    ]
    for old in before:
        new=after[old["case_id"]]
        lines.append(f"| {old['case_id']} | {number(old,'aoa_deg'):.2f} / {number(old,'elevator_deg'):.2f} | "
                     f"{number(new,'aoa_deg'):.2f} / {number(new,'trim_deg'):.2f} | "
                     f"{number(old,'thrust_N'):.0f} / {number(new,'thrust_N'):.0f} | {new['status']} |")
    lines += ["","| Roll test | Before / revised peak (°/s) | Revised status |","|---|---:|---|"]
    for old in old_roll:
        if not old["case_id"].endswith(("_BASE_A_Roll_R100","_BASE_C_Roll_R100")):
            continue
        new=new_roll.get(old["case_id"],{})
        lines.append(f"| {old['case_id']} | {math.degrees(number(old,'peak_roll_rad_s')):.1f} / "
                     f"{math.degrees(number(new,'peak_roll_rad_s')):.1f} | {new.get('status','Missing')} |")
    live=[r for r in static if r["mode"]=="Running" and number(r,"throttle_pct")==100 and number(r,"altitude_ft")==0]
    static_run=next(r for r in live if number(r,"TAS_kt")==0)
    glide=read(out/"Revised/ClimbGlidePerformance.csv")
    lines += ["",
        f"Static full-power evaluation gives {number(static_run,'thrust_N'):.0f} N at "
        f"{number(static_run,'rpm'):.0f} rpm and {number(static_run,'shaft_W')/1000:.1f} kW of shaft power.",
        f"The fixed-state propeller grid records {dict(Counter(r['status'] for r in static))}. "
        "A bound or energy/sign status is retained for review.",""]
    for mode in ("Climb","Idle descent","Windmill","Locked rotor"):
        valid=[r for r in glide if r["mode"]==mode and r["status"]=="Converged" and number(r,"mass_kg")==1600]
        if valid:
            best=max(valid,key=lambda r:number(r,"vertical_mps") if mode=="Climb" else number(r,"glide_ratio"))
            lines.append(f"- {mode}, 1,600 kg at 3,000 ft. Best sampled condition at {number(best,'IAS_proxy_kt'):.0f} kt IAS proxy, "
                         f"vertical speed {number(best,'vertical_mps'):+.2f} m/s, axial propeller force {number(best,'prop_N'):+.0f} N."
                         + (f" Glide ratio {number(best,'glide_ratio'):.2f}:1." if mode!="Climb" else ""))
    lines += ["",
        "The POH 13772-004 windmilling comparison at 3,600 lb and 10,000 ft is 92 KIAS and approximately 8.8:1. "
        "The simulator glide grid below uses 3,000 ft and IAS as an equivalent-air-speed proxy; it is not a like-for-like "
        "certification comparison. Cruise power and climb curves are also estimates. The FLAP FULL geometry and legacy "
        "mass reference should be considered when interpreting stall, climb and approach discrepancies.","",
        "## Verification and limits","",
        f"- Historical approach statuses {dict(old_matrix)}; revised statuses {dict(matrix)}. All 27 cases are retained.",
        f"- Neutral restoration checks {dict(neutral)}. Additional six-DOF motion statuses {dict(dyn)}.",
        f"- Archived comparisons {dict(match)}. Repeated output comparisons {dict(deterministic)}. Wall-clock tests are excluded.",
        f"- Geometry groups inspected {', '.join(item[0] for item in geometry)}. Section forces are attributed by native "
        "solver group. The figures in the geometry table use authored subelements and the projected area at neutral.",
        "- Local mode estimates are reduced-order dimensional linearizations about the sampled trimmed attitude. "
        "They hold shaft and wake response quasi-steady and do not treat the rigid-body limiter as physical damping. "
        "The nonlinear traces retain limiter flags, guard terminations, and non-converged cases.",
        "- The simulator ground roll uses an isolated contact surface. The raw wheel loads include initial compression "
        "transients. Takeoff and landing distance are outside the scope of these engineering probes.",
        "- The native recording round-trip passed. The SR22-specific v6 fixture also round-trips position, RPM, propeller "
        "phase and elevator through the video seek path. Propeller animation remains driven by recorded or simulated phase. "
        "F11, cockpit and MP4 paths were build-checked; no separate visual verification is claimed.","",
    ]
    ground=[r for r in read(out/"Revised/SR22DynamicSummary.csv") if r["mode"] in {"Ground takeoff","Rollout"}]
    if ground:
        lines += ["## Ground observations","",
                  "| Case | Status | Final IAS proxy (kt) | Peak summed wheel normal load (kN) |",
                  "|---|---|---:|---:|"]
        for r in ground:
            lines.append(f"| {r['case']} | {r['status']} | {number(r,'final_IAS_kt'):.1f} | "
                         f"{number(r,'max_wheel_load_N')/1000:.1f} |")
        lines+=["","The contact peaks include large transients and the takeoff runs remained at low speed. This "
                "does not establish credible runway performance. The aerodynamic task leaves those contact parameters for "
                "the separate suspension validation.",""]
    stalls=[r for r in read(out/"StallSpeedEstimates.csv") if r["flow"]=="Propeller isolated" and
            number(r,"mass_kg")==1600 and number(r,"sweep_IAS_proxy_kt")==85]
    lines+=["## Fixed-control stall comparison","",
            "| Model | Flaps (°) | Sampled peak CL | Peak body AoA (°) | Equivalent speed (kt) at 1,600 kg |",
            "|---|---:|---:|---:|---:|"]
    for r in stalls:
        lines.append(f"| {r['model']} | {number(r,'flap_deg'):.0f} | {number(r,'peak_CL'):.3f} | "
                     f"{number(r,'peak_AoA_deg'):.1f} | {number(r,'equivalent_speed_at_peak_kt'):.1f} |")
    lines+=["","These speeds follow from the sampled wings-level peak with propeller force and wash isolated. They are "
            "separate from dynamic stall onset, reachable trim, and handbook calibrated speeds. FULL flap lift remains "
            "below the original prepared performance target.",""]
    follow=out/"Revised/EquilibriumFollowup/EquilibriumTrajectories.csv"
    if follow.is_file():
        lines+=["## Undisturbed flight with and without lateral equilibrium","",
                "| Case | Initial equilibrium | Status | Duration (s) | Maximum bank (°) |",
                "|---|---|---|---:|---:|"]
        for r in read(follow):
            duration=number(r,"duration_s")
            bank=number(r,"bank_max_deg")
            lines.append(f"| {r['case']} | {r['mode']} | {r['status']} | "
                         f"{f'{duration:.1f}' if math.isfinite(duration) else '—'} | "
                         f"{f'{bank:.1f}' if math.isfinite(bank) else '—'} |")
        lines+=["","The approach follow-up starts at 3,500 ft with the same IAS proxy. A full-equilibrium launch uses "
                "the solver's sideslip and fixed aileron/rudder settings. Those settings are held throughout each run; "
                "there is no automatic compensation. Skipped probes document the missing equilibrium.",""]
    cost=read(out/"Revised/PerformanceComparison.csv")
    if cost:
        lines.extend(["## Evaluation cost","",
                      "| Force path | Median / p95 / p99 evaluation (µs) | Median / p95 / p99 propeller (µs) |",
                      "|---|---:|---:|"])
        for r in cost:
            aero=[number(r,k) for k in ("aero_median_us","aero_p95_us","aero_p99_us")]
            prop=[number(r,k) for k in ("prop_median_us","prop_p95_us","prop_p99_us")]
            lines.append(f"| {r['model']} | "+"/".join(f"{x:.1f}" for x in aero)+" | "+"/".join(f"{x:.1f}" for x in prop)+" |")
        lines+=["","The legacy force-path timing uses the original load expressions inside the same executable. "
                "Timing includes headless force capture and varies with host load. Four fixed drag generators are added. "
                "The wing wake is computed once per wing evaluation and reused by its tail panels.",""]
    (out/"EngineeringReport.md").write_text("\n".join(lines),encoding="utf-8")
    (out/"ReferenceSources.md").write_text(
        "# Reference sources\n\n"
        "- [FAA TCDS A00009CH](https://drs.faa.gov/api/content/alf/0f0df675-6bb5-4f48-b9a4-357196605dcb). "
        "SR22 model section, IO-550-N approval, Hartzell/McCauley installations and serial-specific surface travel and weight.\n"
        "- [Cirrus POH 13772-004, 2013 original issue](https://cfi.thomas-daniel.com/POH/pdf/SR22_G5_Perspective.2013-02-01.pdf). "
        "Three-view, 3,600 lb performance comparison, takeoff RPM, glide curve and electrical elevator spring trim description.\n"
        "- [Cirrus POH 13772-001, earlier aircraft](https://www.jasonblair.net/wp-content/uploads/2015/06/Cirrus-SR22-POH.pdf). "
        "Earlier 3,400 lb stall and glide comparisons. Do not apply those as identical model targets.\n"
        "- [UIUC Propeller Data Site](https://m-selig.ae.illinois.edu/props/propDB.html). Coefficient units and definitions "
        "only. Its measured small-propeller maps are not used for the SR22.\n"
        "- [NACA RM L8D09, flap characteristics](https://ntrs.nasa.gov/api/citations/20050080791/downloads/20050080791.pdf). "
        "Plain-flap thin-airfoil loading and hinge-dependent effectiveness. Used as a geometry-based elevator approximation.\n"
        "- Repository SR22Physics preparation package and accepted calibration archives. The installed section curves "
        "and blade geometry are engineering approximations. No proprietary propeller map is used.\n",encoding="utf-8")
    (out/"DataDictionary.md").write_text(
        "# Data dictionary\n\nAngles in degrees, body rates in rad/s unless marked, forces in N, moments in N m, "
        "shaft and propeller powers in W. Body axes X-right, Y-up, Z-aft. Conventional roll is −Mz and yaw is −My. "
        "IAS proxy is equivalent-air-speed conversion at model density. J uses axial true airspeed, revolutions per second "
        "and 78-inch diameter. CP=2π CQ. Efficiency is reported on positive propulsive shaft-power points. Force "
        "balance tables preserve failed and guarded samples. Blade pitch is measured at 75% radius. "
        "Telemetry uses 20 Hz from a 60 Hz flight step and up to 120 Hz propeller integration substeps. The stand-alone "
        "governor study resamples 60/120/240 Hz tests at 20 Hz.\n",encoding="utf-8")
    (out/"BatchInfo.txt").write_text(
        "RelWithDebInfo. Original production --calibration-batch. Revised and repeat --sr22-calibration. "
        "Airbus regression uses the accepted spoiler scheduling, spoiler aerodynamic, lateral and gear batches.\n",
        encoding="utf-8")


def package(out):
    files={p.relative_to(out).as_posix():p for p in out.rglob("*") if p.is_file() and p.name!="ArchiveManifest.json"}
    manifest={n:p.stat().st_size for n,p in sorted(files.items())}
    manifest_file=out/"ArchiveManifest.json"
    manifest_file.write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8")
    full=out.with_name(out.name+".zip")
    seven=Path("C:/Program Files/7-Zip/7z.exe")
    if seven.exists():
        listing=out.with_name(out.name+".archive-list.txt")
        listing.write_text("\n".join([*manifest,manifest_file.name])+"\n",encoding="utf-8")
        with out.with_name(out.name+".compression.log").open("w",encoding="utf-8") as log:
            subprocess.run([str(seven),"a","-tzip","-mx=3","-mmt=on",str(full),"@"+str(listing)],cwd=out,
                           stdout=log,stderr=subprocess.STDOUT,check=True)
    else:
        with ZipFile(full,"x",ZIP_DEFLATED,compresslevel=3) as archive:
            for name,path in files.items():
                archive.write(path,name)
            archive.write(manifest_file,manifest_file.name)
    verified_archive(full,manifest)
    review=out.with_name(out.name+"_Review.zip")
    keep={}
    omitted=[]
    raw_budget=300_000_000
    with ZipFile(review,"x",ZIP_DEFLATED,compresslevel=4) as archive:
        for name,size in manifest.items():
            filename=Path(name).name
            raw="/Telemetry/" in name or filename.startswith(("A320_","A380_","SR22_"))
            priority=name.startswith("Revised/Telemetry/") or (
                name.startswith("Revised/EquilibriumFollowup/Telemetry/") and ("BASE_A" in name or "BASE_C" in name)) or (
                name.startswith(("Before/SR22/","Revised/SR22/")) and any(marker in name for marker in
                    ("Undisturbed","BASE_A_Roll_R100","BASE_C_Roll_R100","ElevatorPulse","ThrottleToIdle")))
            if (raw and (not priority or raw_budget<size)) or name.startswith(("Before/A320/","Before/A380/")) or size>30_000_000:
                omitted.append((name,size))
            else:
                archive.write(files[name],name)
                keep[name]=size
                if raw: raw_budget-=size
        stream=io.StringIO()
        writer=csv.writer(stream)
        writer.writerow(("entry","bytes"))
        writer.writerows(omitted)
        omitted_bytes=stream.getvalue().encode()
        archive.writestr("ReviewOmissions.csv",omitted_bytes)
        keep["ReviewOmissions.csv"]=len(omitted_bytes)
        archive.writestr("ArchiveManifest.json",json.dumps(keep,indent=2)+"\n")
    verified_archive(review,keep)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    out=args.output.resolve()
    regressions=check_regressions(out)
    determinism=check_determinism(out)
    compare_case_tables(out)
    geometry=derive_geometry(out)
    polar_tables(out)
    flight_modes(out)
    parameters(out)
    supplemental(out)
    report(out,regressions,determinism,geometry)
    package(out)


if __name__=="__main__":
    main()
