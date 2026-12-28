"""Collate deterministic mass-property evidence and verify full and review ZIPs."""

import argparse
from collections import Counter, defaultdict
import csv
import filecmp
import hashlib
import io
import json
import math
from pathlib import Path
import subprocess
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from report_airbus_spoiler_calibration import verified_archive


FLEET = ("A320", "A380", "SR22")
TIMINGS = {"PerformanceComparison.csv", "SolverCost.csv", "SpoilerEvaluationCost.csv"}
MASS_TABLES = (
    "AircraftMassPropertyAudit", "OriginalMassProperties", "RevisedMassProperties", "LoadingMatrix",
    "MassComponentBreakdown", "CGEnvelope", "PrincipalAxes", "PrincipalMoments", "RadiusOfGyration",
    "InertiaTensorComparison", "MassPropertyUncertainty", "MassScalingTests", "ForceApplicationPointAudit",
    "StateRestoration", "CGSensitivity", "StaticWheelLoadComparison", "LateralStabilityDerivatives",
    "LongitudinalStabilityDerivatives",
)


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def write(path, columns, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        table = csv.writer(stream)
        table.writerow(columns)
        table.writerows(rows)


def merge(out, name, files, label=True):
    rows = []
    header = None
    for aircraft, file in files:
        with file.open(encoding="utf-8-sig", newline="") as stream:
            records = csv.reader(stream)
            columns = next(records)
            if header is None:
                header = (["aircraft"] if label and "aircraft" not in columns else []) + columns
            for row in records:
                rows.append((([aircraft] if label and "aircraft" not in columns else []) + row))
    write(out / f"{name}.csv", header, rows)


def outputs(folder):
    return {p.relative_to(folder).as_posix(): p for p in folder.rglob("*.csv") if p.name not in TIMINGS}


def rows_bytes(data):
    return sorted(tuple(r) for r in csv.reader(io.StringIO(data.decode("utf-8-sig"), newline="")))


def digest(file):
    checksum = hashlib.sha256()
    while block := file.read(1 << 20):
        checksum.update(block)
    return checksum.digest()


def exact_files(original, revised):
    if filecmp.cmp(original, revised, shallow=False):
        return "Byte identical"
    if original.stat().st_size < 30_000_000 and revised.stat().st_size < 30_000_000:
        if rows_bytes(original.read_bytes()) == rows_bytes(revised.read_bytes()):
            return "Identical reordered"
    return "Different"


def compare_runs(before, after, labels=None):
    prior, current = outputs(before), outputs(after)
    if labels:
        prior = {name: path for name, path in prior.items() if name.split("/")[0] in labels}
        current = {name: path for name, path in current.items() if name.split("/")[0] in labels}
    return [(name, exact_files(prior[name], current[name]) if name in prior and name in current else "Missing or new")
            for name in sorted(prior.keys() | current.keys())]


def archive_comparison(out, stage2):
    local = out / "FlightRegression"
    archives = out.parent
    result = []
    latest = stage2
    for suite, source in (
        ("MultiAircraft", latest / "MultiAircraft"), ("SR22", latest / "Revised"),
        ("Scheduling", latest / "Scheduling"), ("A320-Lateral", latest / "A320-Lateral"),
        ("A380-Lateral", latest / "A380-Lateral"),
    ):
        result.extend(("Latest accepted Stage 2 directory", suite, name, status)
                      for name, status in compare_runs(source, local / suite))
    sources = [
        ("A320GearDragCalibration_20261227_150324_115.zip", "", "A320-Gear"),
        ("A320LateralStabilityCalibration_20261227_200736_874.zip", "Revised/", "A320-Lateral"),
        ("A380CleanWingCalibration_20261227_153937_607.zip", "Revised/", "A380-Clean"),
        ("A380CleanAerodynamicsStage2_20261227_161624_886.zip", "Revised/", "A380-Stage2"),
        ("A380HighLiftCalibration_20261227_164722_274.zip", "Revised/", "A380-HighLift"),
        ("A380GearDragCalibration_20261227_172059_017.zip", "Revised/", "A380-Gear"),
        ("A380LateralStabilityCalibration_20261227_194018_973.zip", "Revised/", "A380-Lateral"),
        ("AirbusSpoilerCalibration_20261227_215532_907.zip", "Revised/", "Spoiler"),
        ("AirbusSpoilerScheduling_20261227_231520_205.zip", "Run/", "Scheduling"),
        ("AirbusSpoilerScheduling_20261227_231520_205.zip", "Spoiler-Aerodynamics/", "Spoiler"),
    ]
    for archive, prefix, suite in sources:
        with ZipFile(archives / archive) as source:
            entries = set(source.namelist())
            for name, file in sorted(outputs(local / suite).items()):
                prior = prefix+name
                if prior not in entries:
                    continue
                info = source.getinfo(prior)
                status = "Historical model differs"
                if file.stat().st_size == info.file_size:
                    with source.open(info) as archived, file.open("rb") as current:
                        if digest(archived) == digest(current):
                            status = "Byte identical"
                if status != "Byte identical" and max(info.file_size, file.stat().st_size) < 10_000_000:
                    if rows_bytes(source.read(info)) == rows_bytes(file.read_bytes()):
                        status = "Identical reordered"
                result.append((archive, suite, name, status))
    write(out/"AcceptedArchiveComparison.csv", ("reference","suite","path","status"), result)
    accepted = Counter(row[3] for row in result if row[0].startswith("Latest"))
    historical = Counter(row[3] for row in result if not row[0].startswith("Latest"))
    return accepted,historical


def modes(out):
    headers = ("aircraft","case","model","mode","real_rad_s","imag_rad_s","period_s","damping_ratio","time_constant_s")
    sets = {}
    for axis, variables in (("Lateral", ("Beta","p","r")), ("Longitudinal", ("Speed","AoA","q"))):
        grouped = defaultdict(dict)
        for row in read(out / f"{axis}StabilityDerivatives.csv"):
            if row["step"]=="0.5" and row["variable"] in variables and row["status"]=="Evaluated":
                grouped[row["aircraft"],row["case"],row["model"]][row["variable"]] = row
        lines = []
        for (aircraft,case,model), data in sorted(grouped.items()):
            if not all(key in data for key in variables):
                continue
            rows = [data[k] for k in variables]
            p = rows[0]
            mass, speed = float(p["mass_kg"]),float(p["TAS_mps"])
            alpha,pitch = math.radians(float(p["alpha_deg"])),math.radians(float(p["pitch_deg"]))
            slope = pitch-alpha
            m = np.zeros((4,4))
            if axis=="Lateral":
                m[0,:3]=[float(r["dY_N"])/(mass*speed) for r in rows]
                m[0,1:]+=[math.sin(alpha),-math.cos(alpha),9.80665*math.cos(pitch)/speed]
                i=np.array([[float(p["Iroll"]),float(p["Iroll_yaw"])],
                            [float(p["Iroll_yaw"]),float(p["Iyaw"])]])
                m[1:3,:3]=np.linalg.solve(i,np.array([[float(r["dL_Nm"]) for r in rows],
                                                      [float(r["dN_Nm"]) for r in rows]]))
                m[3,1:3]=[1,math.tan(pitch)]
            else:
                m[0,:3]=[float(r["dAlong_N"])/mass for r in rows]
                m[0,1]+=9.80665*math.cos(slope)
                m[0,3]=-9.80665*math.cos(slope)
                m[1,:3]=[-float(r["dNormal_N"])/(mass*speed) for r in rows]
                m[1,1]+=9.80665*math.sin(slope)/speed
                m[1,2]+=1
                m[1,3]=-9.80665*math.sin(slope)/speed
                m[2,:3]=[float(r["dPitch_Nm"])/float(p["Ipitch"]) for r in rows]
                m[3,2]=1
            poles=np.linalg.eigvals(m)
            real=sorted((v for v in poles if abs(v.imag)<1e-8),key=abs)
            osc=sorted((v for v in poles if v.imag>1e-8),key=lambda x:x.imag)
            for i,v in enumerate([*real,*osc]):
                name="Unclassified"
                if axis=="Lateral":
                    if len(real)==2 and i<2: name=("Spiral","Roll subsidence")[i]
                    elif i>=len(real): name="Dutch roll"
                if axis=="Longitudinal" and len(osc)==2 and i>=len(real):
                    name=("Phugoid","Short period")[i-len(real)]
                lines.append((aircraft,case,model,name,v.real,v.imag,2*math.pi/v.imag if v.imag>1e-8 else "",
                              -v.real/abs(v) if abs(v)>0 else "",1/abs(v.real) if abs(v.real)>1e-8 else ""))
        write(out/f"{axis}ModeAnalysis.csv",headers,lines)
        sets[axis]=lines
    return sets


def telemetry_metrics(out):
    rows=[]
    for aircraft in FLEET:
        for file in sorted((out/"MassBatch"/aircraft/"Telemetry").glob("*.csv")):
            peak_pitch=peak_yaw=max_load=max_abs_aoa=0.
            rates=[]
            with file.open(encoding="utf-8-sig",newline="") as stream:
                for r in csv.DictReader(stream):
                    val=lambda key: float(r.get(key) or 0.)
                    pitch,yaw,roll=map(val,("pitch_rate_rad_s","yaw_rate_rad_s","roll_rate_rad_s"))
                    peak_pitch=max(peak_pitch,abs(pitch))
                    peak_yaw=max(peak_yaw,abs(yaw))
                    max_abs_aoa=max(max_abs_aoa,abs(val("AoA_deg")))
                    lift=sum(val(k) for k in ("left_wing_lift_N","right_wing_lift_N","left_tail_lift_N","right_tail_lift_N"))
                    weight=val("mass_kg")*9.80665
                    max_load=max(max_load,abs(lift/weight) if weight else 0)
                    rates.append((val("time_s"),pitch,yaw,roll))
            acceleration=max((max(abs((b-a)/(q[0]-p[0])) for a,b in zip(p[1:],q[1:]))
                              for p,q in zip(rates,rates[1:]) if q[0]>p[0]),default=0)
            rows.append((aircraft,file.stem,peak_pitch,peak_yaw,max_load,max_abs_aoa,acceleration,len(rates)))
    write(out/"DynamicTelemetryMetrics.csv",("aircraft","trace","max_pitch_rate_rad_s","max_yaw_rate_rad_s","peak_abs_lift_over_weight",
           "max_abs_AoA_deg","max_sampled_axis_accel_rad_s2","sample_count"),rows)
def manifests(out):
    root=out/"MassBatch"
    all_rows=[]
    tests_at_root=("ParallelAxisTests","RigidBodyForceResponse","RigidBodyTorqueResponse","AngularMomentumConservation")
    for name in tests_at_root:
        path=root/f"{name}.csv"
        for i,row in enumerate(read(path),2):
            all_rows.append(("Isolated rigid body",row.get("case",row.get("rate_hz","")),row["status"],path.relative_to(out).as_posix(),i))
    for aircraft in FLEET:
        for name in ("LoadingMatrix","MassScalingTests","StateRestoration","StateRestorationApproach",
                     f"{aircraft}TrimComparison",f"{aircraft}DynamicComparison"):
            path=root/aircraft/f"{name}.csv"
            for i,row in enumerate(read(path),2):
                all_rows.append((aircraft,row.get("case",row.get("policy","")),row["status"],path.relative_to(out).as_posix(),i))
    for aircraft in FLEET:
        path=root/aircraft/"StaticWheelLoadComparison.csv"
        for i,row in enumerate(read(path),2):
            if row["status"]=="Guard":
                all_rows.append((aircraft,row["case"],"Ground guard",path.relative_to(out).as_posix(),i))
    for folder in ("FlightRegression","PostRegression"):
        for line in (out/folder/"Execution.log").read_text().splitlines():
            if line:
                name, _, code=line.rpartition(" exit ")
                all_rows.append((folder,name,"Process passed" if code=="0" else f"Process exit {code}",f"{folder}/Execution.log",""))
        for group in ("MultiAircraft","SR22","A320-Lateral","A380-Lateral","Scheduling","A380-HighLift","A380-Gear","A320-Gear","Spoiler"):
            for candidate in ("TestManifest.csv","DiagnosticManifest.csv"):
                file=out/folder/group/candidate
                if file.exists():
                    for i,row in enumerate(read(file),2):
                        all_rows.append((folder,row.get("case_id",row.get("case","")),row.get("status","Recorded"),
                                         file.relative_to(out).as_posix(),i))
    write(out/"TestManifest.csv",("suite","case","status","source","line"),all_rows)
    return Counter(r[2] for r in all_rows if r[0] in FLEET or r[0]=="Isolated rigid body")


def replay(out):
    paths=(
        ("A320", "PostRegression/A320-Lateral/A320ControlFixture.bin", "PostRegression/A320-Lateral/NativeReplayCompatibility.csv"),
        ("A320 archived", "PostRegression/Before/A320ControlFixture.bin", "PostRegression/A320-Lateral/BaselineReplayCompatibility.csv"),
        ("SR22", "PostRegression/SR22/SR22RecordingFixture.bin", "PostRegression/SR22/SR22ReplayCompatibility.csv"),
    )
    rows=[]
    for kind, recording, result in paths:
        for row in read(out/result):
            seek=row.get("seek_ok",row.get("seek_for_video","0"))
            rows.append((kind,row["version"],recording,result,"Pass" if seek=="1" and (out/recording).exists() else "Failure"))
    a380="A380Replay/A_original/NativeReplayCompatibility.csv"
    if (out/a380).is_file():
        for row in read(out/a380):
            fixture="A380Replay/A_original/"+row["direction"]+".bin"
            rows.append(("A380 "+row["direction"],row["version"],fixture,a380,
                         "Pass" if row["seek_ok"]=="1" and (out/fixture).exists() else "Failure"))
    if any(row[-1]!="Pass" for row in rows):
        raise RuntimeError("Replay fixture check failed")
    write(out/"ReplayCompatibility.csv",("aircraft","version","fixture","source","status"),rows)
    return rows


def package(out):
    manifest={p.relative_to(out).as_posix():p.stat().st_size
              for p in sorted(out.rglob("*")) if p.is_file() and p.name!="ArchiveManifest.json"}
    (out/"ArchiveManifest.json").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8")
    include=out.with_name(out.name+".archive-list.txt")
    include.write_text("\n".join([*manifest,"ArchiveManifest.json"])+"\n",encoding="utf-8")
    full=out.with_name(out.name+".zip")
    with out.with_name(out.name+".compression.log").open("w",encoding="utf-8") as log:
        subprocess.run(["C:/Program Files/7-Zip/7z.exe","a","-tzip","-mx=3","-mmt=on",str(full),"@"+str(include)],
                       cwd=out,stdout=log,stderr=subprocess.STDOUT,check=True)
    verified_archive(full,manifest)
    package_review(out,manifest)


def package_review(out,manifest):
    review=out.with_name(out.name+"_Review.zip")
    chosen,omitted={},[]
    budget=220_000_000
    with ZipFile(review,"x",ZIP_DEFLATED,compresslevel=4) as bundle:
        for name,size in manifest.items():
            parts=Path(name).parts
            raw="Telemetry" in parts or (len(parts)>=3 and parts[0] in {"FlightRegression","PostRegression"} and
                                         Path(name).name.startswith(("A320_","A380_","SR22_")) and parts[-1].endswith(".csv"))
            sample=parts[0]=="MassBatch" and raw and any(key in parts[-1] for key in ("BASE_A","BASE_C")) and any(
                parts[-1].endswith(f"_{i}.csv") for i in (0,1,2,3,6,9,10,11,12))
            if parts[0]=="PostRegression" and parts[-1]=="PanelForceBreakdown.csv":
                retained=Path("FlightRegression",*parts[1:]).as_posix()
                if retained in manifest and filecmp.cmp(out/name,out/retained,shallow=False):
                    omitted.append((name,size,"Byte-identical copy retained at "+retained))
                    continue
            if parts[0]=="Repeat" or (raw and (not sample or size>budget)) or (size>18_000_000 and not sample):
                omitted.append((name,size,"Deterministic repeat" if parts[0]=="Repeat" else "Raw evidence retained in full archive"))
                continue
            bundle.write(out/name,name)
            chosen[name]=size
            if raw: budget-=size
        content=io.StringIO()
        writer=csv.writer(content)
        writer.writerow(("entry","bytes","reason"))
        writer.writerows(omitted)
        omissions=content.getvalue().encode()
        bundle.writestr("ReviewOmissions.csv",omissions)
        chosen["ReviewOmissions.csv"]=len(omissions)
        bundle.writestr("ArchiveManifest.json",json.dumps(chosen,indent=2)+"\n")
    verified_archive(review,chosen)


def engineering(out, repeat, post, accepted, historical, tests, mode_results, replay_results):
    original={r["case"]:r for r in read(out/"OriginalMassProperties.csv")}
    principal=read(out/"PrincipalMoments.csv")
    loading=read(out/"LoadingMatrix.csv")
    restore=read(out/"StateRestoration.csv")+read(out/"StateRestorationApproach.csv")
    force=read(out/"ForceApplicationPointAudit.csv")+read(out/"ForceApplicationPointAuditApproach.csv")
    ground=read(out/"StaticWheelLoadComparison.csv")
    ground_last={}
    for r in ground:
        if r.get("station"):
            key=r["aircraft"],r["policy"]
            prior=ground_last.get(key)
            if not prior or float(r["elapsed_s"])>=float(prior["elapsed_s"]):
                ground_last[key]=r
    launch_rows=[]
    stability=[]
    for aircraft in FLEET:
        launch_rows.extend(read(out/f"{aircraft}DynamicComparison.csv"))
        stability.extend(read(out/f"{aircraft}TrimComparison.csv"))
    repeated=Counter(s for _,s in repeat)
    production=Counter(s for _,s in post)
    loading_status=Counter(r["status"] for r in loading)
    flight_status=Counter(r["status"] for r in launch_rows)
    references={}
    for r in force:
        if r.get("moment_prediction_error_Nm"):
            a=r["aircraft"]
            max_error=references.get(a,0)
            references[a]=max(max_error,float(r["moment_prediction_error_Nm"]))
    report=[f"# A320, A380 and SR22 mass, CG and inertia audit", "",
        "## Engineering decision", "",
        "The live aircraft keep their accepted CG and inertia. All three tensors pass symmetry, definiteness and principal-moment tests. The two Airbus tensors are legacy mesh-derived quantities which include a 3× multiplier. The SR22 tensor is explicitly authored. The available references constrain weight, loading stations and dimensions, but do not substantiate replacement aircraft tensors or installed flight-measured mass distributions.",
        "",
        "The focused production correction rotates a body-authored lever when a force generator is in world frame. The isolated test applies one off-CG force in both frames at a non-identity attitude. Engine, aerodynamic and normal contact loads already use body frame, and gravity follows CG, so normal accepted flight results should agree with the previous build.",
        "",
        "| Aircraft | Runtime/reference mass (kg) | CG X / Y / Z (m) | I roll / pitch / yaw (kg m²) | Principal triangle margin (kg m²) |",
        "|---|---:|---|---|---:|"]
    for code in FLEET:
        r = original[code]
        margin=next(x["triangle_margin_kg_m2"] for x in principal if x["case"]==code+"_Accepted")
        cg=" / ".join(format(float(r["cg_"+axis+"_m"]),".4f") for axis in ("x","y","z"))
        report.append(f"| {code} | {float(r['mass_kg']):,.0f} | {cg} | "
                      f"{float(r['Izz']):,.0f} / {float(r['Ixx']):,.0f} / {float(r['Iyy']):,.0f} | {float(margin):,.1f} |")
    report += ["", "## Coordinate and source audit", "",
        "Native body X points right, Y up and Z aft. Positive nose-up pitch is +X. Conventional positive roll and yaw are −Z and −Y. Conventional inertia is the full basis transform into forward/right/down. Off-diagonal elements retain the tensor signs; the corresponding classical products of inertia have the negative of the exposed matrix entries.",
        "",
        "TrackerAirbusRigidBody.cpp installs the retained CG/tensor from the legacy mesh version; the A320 visual alignment belongs to TrackerAircraftExterior and is independent. RigidBodyMeshManager.cpp set the legacy mass-channel multiplier to 3. The small lateral offsets have mesh provenance. No separate asymmetric load manifest supports treating them as genuine asymmetric loading. The bounded component presets use symmetric centres by default. The lateral CG probes show the effect on the actual force arm without modifying production geometry.",
        "",
        "SR22RigidBody.cpp installs a fixed CG at (0, 1.0, −1.45) m and a body tensor whose principal triangle margin is only 150 kg m². That margin is positive, so the matrix is realizable, but it does not prove the underlying aircraft inertia or justify moving it to solve the three low-speed trim limits. The user-visible alternative loading result is a diagnostic, never part of the live aircraft control path.",
        "",
        "The A320's +1.027 mm native lateral offset creates around 630 N·m at 62,500 kg in the upward-load-only lever calculation. "
        "The corresponding A380 −6.577 mm offset produces about 25.8 kN·m in magnitude at 400,000 kg. These are reference effects "
        "before adding aerodynamic asymmetry, intrinsic moments or changes in force direction. Symmetric component models keep X near zero.",
        "",
        "The force path uses authored attachments, one subtraction of CG and the right-handed cross product. GSRigidBody adds ω × r for sectional airflow. RigidBody integrates F/m in world coordinates and I⁻¹(M − ω × Iω) in body coordinates. It retains the 100 MN·m torque guard and normalises its quaternion every update. Explicit rate integration produces bounded, timestep-dependent torque-free energy and angular-momentum drift over the tested duration. It is not a momentum-preserving integrator.",
        "",
        "For an unchanged wrench applied at a fixed station and zero rates, shifting CG by Δ changes the moment by −Δ × F. The computed principal axes have consistent handedness; the axis signs themselves are arbitrary. Inertia units throughout are kg m². Test CSV headers expose signed conventional roll/yaw where applicable and the actual native matrix elsewhere.",
        "",
        "## Loading and CG modelling", "",
        "The bounded component model adds each empty structure group once, adds only usable fuel and named payload groups, and rotates component tensors before applying the parallel-axis theorem. Local component inertia uses uniform boxes with dimensions in MassComponentAssumptions.csv; these are component approximations rather than a whole-aircraft bounding box. The SR22 fuel, seat and baggage spacing comes from POH station differences tied to an estimated native fuel station. Airbus tanks and nacelle centres are footprint estimates. Exact upper/lower cabin equipment distribution, useful fuel split and operator empty mass are not available.",
        "",
        "The provisional screen flags or rejects mass, fuel, occupant and CG bounds without clamping. Selected landing-reference limits are reported separately. The simulator MAC is estimated by projecting the authored wing-section boundaries into the XZ plane. Registration to as-weighed manufacturer station dimensions is unavailable, so those percentages must not be compared directly with certified MAC envelopes. The public references are loading context, not authorization to dispatch aircraft.",
        "",
        f"Isolated loading cases {dict(loading_status)}. Alternative uncertainty rows move variable groups longitudinally and vertically and vary their local inertia by ±20%. These are deterministic sensitivity scenarios rather than statistical confidence intervals.",
        "",
        "Simulator policy is unchanged. Construction sets default scalar mass and fixed CG/tensor. Reset clears kinematics, controls and contact state while retaining the configured mass properties. Applying a calibration solution restores the authored CG/tensor used by the isolated solver, including after a replay with a different recorded CG, and sets the exact scalar test mass, solved pose and controls. There is no live fuel-transfer or fuel-burn mass update. The F11 Mass Properties tab displays the current runtime state and separate inspection presets; selecting a preset has no effect on the live aircraft.",
        "",
        "## Force arms, trim, stability and ground contact", "",
        f"Maximum fixed-state force-arm error by aircraft (N·m): {references}. {len(restore)} repeated sample sequences restored state. The A380 residual parasite load was explicitly identified as a force-only contribution at the current CG. Gravity also follows the current CG. Those two audited cases correctly have zero change in moment under a CG shift. The SR22 parasite load uses a fixed authored station. Active distributed aerodynamic control surfaces inherit their individual panel arms, and intrinsic moments are reported separately.",
        "",
        f"Dynamic outcomes {dict(flight_status)}. Thermodynamic and aerodynamic coefficients are unchanged. Hypothetical changes in pitch trim follow changed force arms; changes in angular acceleration and subsequent trajectories also depend on the changed full tensor. The trim and dynamic tables retain limits, failed trims and guard results. The full FlightRegression and PostRegression trees retain powered and windmilling SR22, A320/A380 approach matrices, gear, high lift, lateral and spoiler evidence.",
        "",
        "The derivative analysis uses 0.25° and 0.5° or corresponding angular-rate perturbations. Normalisation uses q, reference wing area, span and S/b for the longitudinal derivative reference chord. The local lateral modes include roll/yaw product-of-inertia coupling, and the reduced longitudinal approximation uses pitch inertia. These mode estimates treat loading, controls and propeller/engine operating state quasi-steadily. The nonlinear telemetry includes actual integrator response and guards. Heading variation should not be interpreted as yaw rate.",
        "",
        "| Aircraft | Policy | Last probe wheel load (N) | Ideal total load (N) | Last pitch (°) |",
        "|---|---|---:|---:|---:|"]
    for (aircraft,policy),r in sorted(ground_last.items()):
        report.append(f"| {aircraft} | {policy} | {float(r['actual_total_N']):,.0f} | {float(r['ideal_total_N']):,.0f} | {float(r['pitch_deg']):.3f} |")
    report += ["", "Static ground estimates use longitudinal balance with equal main load splits. The A380 has four main stations, so force-and-moment equilibrium alone cannot determine their individual loads. Numerical wheel loads come from the unchanged contact system. The returned pitch/bank, guard rows and transient vertical speed are part of the evidence. No braking, suspension or ground-friction calibration was attempted.",
        "", "## Regression, build and replay", "",
        f"- Final repeated mass diagnostics {dict(repeated)}. Host timings and archive timestamps are excluded.",
        f"- Pre/post production comparison {dict(production)}. Latest accepted archive context {dict(accepted)}. Earlier historical versions {dict(historical)}; differences from those interchangeable-named historical tables reflect superseded calibration stages or test coverage, and are not the pre/post comparator.",
        f"- Dedicated numerical and diagnostic status totals {dict(tests)}. The native recording and mass-property CTests passed after an initial build caught C++17 compatibility and Qt page-parent types. The first force-audit attempt exposed the intentional A380 CG-applied parasite exception; its raw row and diagnostic log are retained.",
        f"- Replay fixtures checked {', '.join(kind+' v'+version for kind,version,*_ in replay_results)}. Existing recorded CG is replayed by GSRigidBody; legacy BIN files do not carry enough data to reconstruct fuel, payload or the complete inertia tensor. No schema change. Replay CSVs and flight solver tests preserve the original channels.",
        "- Harrier is represented in the lateral regression tables. Audi was checked by scope and the shared force-path audit; no interactive Audi driving or aircraft visual inspection was performed.",
        "- The SDK pointer and unrelated airport, controls, avionics, recording and rendering code were left unchanged.",
        "", "## Interpretation of the SR22 counterfactuals", "",
        "The accepted model still reaches its manual trim stop in all three 75 kt cases. The component cases move CG aft by roughly "
        "0.29–0.30 m at the tested masses; all three then meet the existing longitudinal residual criteria. This does not validate "
        "the new loading distribution. The heavy SR22 estimate also reaches the ground-test guard during settling. The counterfactuals "
        "show material CG sensitivity but do not justify promoting these estimates into the live model.",
        "", "See ReferenceSources.md and DataDictionary.md for provenance and CSV definitions.", ""]
    (out/"EngineeringReport.md").write_text("\n".join(report),encoding="utf-8")
    brief=f"""# Executive summary

- The three active mass-property tensors are realizable and retained. The Airbus tensors have a legacy mesh-derived 3× multiplier; the SR22 tensor is explicitly authored. Component estimates are available in F11 and isolated tests.
- The shared off-centre force application uses a lever in the same frame as the force. Tested maximum CG-shift moment error {max(references.values(),default=0):.6g} N·m.
- Determinism {dict(repeated)}. Pre/post production comparison {dict(production)}. Build, mass tests and native recording checks passed.
- Isolated estimates do not validate certified load envelopes or inertia. Production aircraft retain mass-only calibration changes and the reviewed contact/recording behaviour.
"""
    (out/"ExecutiveSummary.md").write_text(brief,encoding="utf-8")
def sources(out):
    (out/"ReferenceSources.md").write_text("""# Reference sources and applicability

| Aircraft or method | Source and location | Published evidence | Applicability to the simulator |
|---|---|---|---|
| A320-200 CFM56 | [Airbus airport planning AC A320, June 2024, §2-1-1 and ground loading plots](https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2024-06/AC_A320_0624.pdf) | 37.57 m fuselage length, 34.10 m wing span for the wingtip-fence geometry, variant mass tables and 23,859 L CFM ceo base usable fuel at stated density 0.785 kg/L | Envelope and total-capacity context. The 42.8 t simulator empty basis, tank splits, and component mass positions are estimates or legacy simulator properties. |
| A320-214 | [EASA.A.064, A320 series, maximum certified weights and weight variants](https://www.easa.europa.eu/en/downloads/16507/en) | A320-214 type-family maxima listed to 78 t takeoff, 66 t landing and 62.5 t zero fuel, subject to AFM variant | We use conservative 77 / 64.5 / 61 t planning limits for the illustrative model. They are not a registered-tail AFM. |
| CFM56-5B | [EASA.E.003, §§III.3–4, engine dimensions and dry weight](https://www.easa.europa.eu/en/downloads/7797/en) | Dry engine mass depends on subvariant and equipment | A rounded 2,400 kg engine group approximates the SAC installation basis. Dry and installed masses and nacelle alignment are distinct. |
| A380-841, Trent 970 | [EASA.A.110, A380-841–842 engine section and weight variants](https://www.easa.europa.eu/sites/default/files/dfu/TCDS_EASA_A_110_A380_Iss_16_0.pdf), [A.110 noise certificate §A380-841](https://www.easa.europa.eu/sites/default/files/dfu/TCDSN%20EASA.A.110%20Issue16.pdf) | Trent 970-84 and a listed 575 t/395 t takeoff/landing weight pair | Weight variant context, not a universal model limit. 373 t is the estimate's zero-fuel screening limit. |
| A380-800 | [Airbus AC A380, §§2-1 and 2-2, general characteristics](https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2023-12/ac_a380_1223.pdf) | 72.73 m length, 79.75 m span; 253,983 kg planning usable fuel at 0.785 kg/L varies with stated assumptions | Combined usable limit; wing, centre and trim compartments are provisional splits. 276.8 t is the simulator reference, not a measured operator empty CG and inertia. |
| Trent 900 | [EASA.E.012, §III.4 dry weight](https://www.easa.europa.eu/en/downloads/7779/en#page=9) | 6,246 kg dry engine | Rounded to 6,250 kg per engine; including nacelles and hardware would require a distinct installation model. |
| SR22 IO-550-N | [FAA A00009CH, normally aspirated model §II](https://drs.faa.gov/api/content/alf/0f0df675-6bb5-4f48-b9a4-357196605dcb#page=4) | 3,400/3,600 lb serial variants, 3,400 lb zero-fuel where applicable, fuel capacities and flap differences | Mixed project basis retained. The 0/16/32° model should not be assumed to be the same serial block as the 3,600 lb limit. |
| SR22 loading | [Cirrus 13772-004, §§2 and 6, weight and balance](https://cfi.thomas-daniel.com/POH/pdf/SR22_G5_Perspective.2013-02-01.pdf#page=182) | FS 143.5 front, FS 180 rear, FS 208 baggage, FS 154.9 fuel (inches); up to 92 US gal usable; 130 lb baggage | Station separations and nominal 6 lb/gal used. FAA normal-category aft limit 148.1 in for the cited 3,600 lb serial range remains a published datum value. FS-to-body fuel station anchor is estimated, native CG limits cannot be certified using it. The representative 1,060 kg empty and 238 kg firewall-forward group are assumptions. |
| Method | [FAA Weight and Balance Handbook chapter 2](https://www.faa.gov/sites/faa.gov/files/2023-09/Weight_Balance_Handbook.pdf), [SFTE Reference Handbook chapter 7](https://society-of-flight-test-engineers.github.io/quarto-handbook/07-mass-properties.html) | Moment datum, wheel weighing, measured principal inertia and parallel-axis correction | Mathematical and test-method support. No primary source cited here supplies the represented fleet's exact installed inertia tensors. |

The real envelopes are weight-dependent and datum-dependent. The estimated native Z screen and projected MAC in CGEnvelope.csv are simulator diagnostics. Engine thrust application points, mesh offsets, tank stations and fitted component centres use different semantics.
""",encoding="utf-8")
    (out/"DataDictionary.md").write_text("""# Mass-property batch dictionary

The accepted and revised mass property tables describe the same active state. LoadingMatrix and MassComponentBreakdown contain hypothetical separate estimates, whose outcomes are labelled in each root and aircraft-specific table.

- Body axes X right, Y up, Z aft. Body tensors list signed kg m² elements. Conventional axes are forward, right, down. Force vectors are N; moments are N·m. Positive conventional roll and yaw are −body Z and −body Y.
- Principal axes are body-coordinate unit vectors in increasing principal-moment order. Their sign is not unique. Triangle margin is the two smaller principal moments minus the largest. Radius equals sqrt(I/m).
- Masses are kg and stations are m. The MAC is a projected simulation planform metric, independent of real-aircraft station limits. A blank denotes unavailable.
- Archived cruise speed units remain Mach for the Airbuses and TAS for the SR22; approach uses the pre-existing IAS/EAS proxy. Atmospheric calculations and force geometry are unchanged.
- Ground theoretical loads use equal splitting between main stations and balance about their mean Z. Measured values are projected contact forces. Initial transients, guard rows and optional diagnostic load estimates remain part of the result.
- Lateral and longitudinal derivative tables are centred differences, with dimensional and normalized forms. Finite differences 0.25 and 0.5 degrees or degrees/s are converted to radians; speed varies in m/s. Mode tables are reduced-order, eigenmode estimates, not measured aircraft modes.
- ForceApplicationPointAudit includes applied force, authored attachment or representative group position, its arm, baseline moment, measured and expected moment shift, intrinsic torque and errors. Two CG-following groups are distinguished from fixed arms.
- DynamicTelemetryMetrics provides sampled angular accelerations and a lift-over-weight proxy. The complete time traces expose attitude, sideslip, rates, propulsion, loads and limiter behaviour.
- AerodynamicRegression compares pre/post production with the accepted fixed properties. Older archive comparison is historical and preserves known calibration changes. Determinism compares the two final dedicated mass batches and omits host timings.
- TestManifest links source evidence, stage and row. ReviewOmissions lists files retained only in the full package. ArchiveManifest maps every archived member except itself to its uncompressed byte size.
""",encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("stage2",type=Path)
    parser.add_argument("--report-only",action="store_true")
    args=parser.parse_args()
    out=args.output.resolve()
    mesh=out/"MassBatch"
    for name in MASS_TABLES+("ForceApplicationPointAuditApproach","StateRestorationApproach"):
        merge(out,name,[(code,mesh/code/f"{name}.csv") for code in FLEET])
    boxes=[]
    for row in read(out/"MassComponentBreakdown.csv"):
        kg=float(row["mass_kg"])
        x,y,z=(float(row["local_I"+a+a]) for a in "xyz")
        dimensions=[math.sqrt(max(0.,6*value/kg)) for value in (y+z-x,x+z-y,x+y-z)]
        boxes.append((row["case"],row["component"],kg,*dimensions,"Uniform local component box"))
    write(out/"MassComponentAssumptions.csv",("case","component","mass_kg","size_x_m","size_y_m","size_z_m","local_model"),boxes)
    for code in FLEET:
        for leaf in ("DynamicComparison","TrimComparison"):
            target=code+leaf+".csv"
            (out/target).write_bytes((mesh/code/target).read_bytes())
    for name in ("ParallelAxisTests","RigidBodyForceResponse","RigidBodyTorqueResponse","AngularMomentumConservation"):
        target=name+".csv"
        (out/target).write_bytes((mesh/target).read_bytes())
    repeated=compare_runs(mesh,out/"Repeat")
    write(out/"DeterminismComparison.csv",("path","status"),repeated)
    labels=("MultiAircraft","SR22","Scheduling","A320-Lateral","A380-Lateral")
    post=compare_runs(out/"FlightRegression",out/"PostRegression",labels)
    write(out/"AerodynamicRegression.csv",("path","status"),post)
    other=[(p,s) for p,s in post if "OtherAircraft" in p]
    other.append(("Audi","Static scope check only"))
    write(out/"OtherAircraftRegression.csv",("path","status"),other)
    accepted,historical=archive_comparison(out,args.stage2.resolve())
    test_counts=manifests(out)
    mode_results=modes(out)
    telemetry_metrics(out)
    replays=replay(out)
    sources(out)
    engineering(out,repeated,post,accepted,historical,test_counts,mode_results,replays)
    (out/"BatchInfo.txt").write_text(
        "Build: RelWithDebInfo. Flight physics: 60 Hz. Isolated timestep tests: 60, 120, 240 and 960 Hz.\n"
        "Mass batches: --mass-properties-batch twice. Baseline and post regression command logs inside each tree.\n"
        "Post flight regression was executable-tested after the shared force correction. Later changes were isolated probe and F11 geometry diagnostics only.\n"
        "Repository and SDK revisions: InitialGitStatus.txt. Published source and condition references: ReferenceSources.md.\n",encoding="utf8")
    if not args.report_only:
        package(out)


if __name__=="__main__":
    main()
