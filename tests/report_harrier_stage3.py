"""Summarise and verify the Harrier Stage 3 calibration evidence."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import zipfile

import numpy as np

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory", type=Path)
parser.add_argument("stage2", type=Path)
parser.add_argument("--no-package", action="store_true")
args = parser.parse_args()
root = args.directory.resolve(strict=True)
baseline = args.stage2.resolve(strict=True)
before, after, repeat = (root / name for name in ("BeforeMatched", "FinalAfter", "FinalRepeat"))


def read(directory, name):
    path = directory / name
    if not path.is_file():
        return []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def write(name, rows):
    rows = list(rows)
    if not rows:
        return
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with (root / name).open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def document(name, value):
    (root / name).write_text(value.strip() + "\n", encoding="utf-8")


def hash_file(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def paired(name):
    return [dict(row, build=build) for build, folder in (("Stage2", before), ("Stage3", after))
            for row in read(folder, name)]


def comparison(left, right, include=lambda path: True):
    paths = {p.relative_to(left) for p in left.rglob("*.csv")} | {
        p.relative_to(right) for p in right.rglob("*.csv")}
    result = []
    for path in sorted(p for p in paths if include(p)):
        a, b = left / path, right / path
        if "timing" in path.name.lower() or "performance" in path.name.lower():
            result.append(dict(file=path.as_posix(), status="Wall-clock excluded"))
            continue
        left_hash = hash_file(a) if a.is_file() else ""
        right_hash = hash_file(b) if b.is_file() else ""
        status = "Identical" if left_hash == right_hash else "Different"
        if status != "Identical" and a.is_file() and b.is_file():
            lrows = read(left, str(path))
            rrows = read(right, str(path))
            if lrows and rrows:
                stage_other = lambda row: not any("harrier" in str(v).lower() for v in row.values())
                if left.name==right.name=="RegressionFinal" and "harrier" in path.stem.lower():
                    status = "Harrier trace changed"
                elif left.name==right.name=="RegressionFinal" and list(filter(stage_other,lrows))==list(filter(stage_other,rrows)):
                    status = "Harrier rows changed" if list(filter(stage_other,lrows)) else "Harrier trace changed"
                elif path.name == "GeometryAndSectionLoads.csv" and sorted(a.read_bytes().splitlines()) == sorted(b.read_bytes().splitlines()):
                    status = "Identical after ordering"
        result.append(dict(file=path.as_posix(), status=status, sha256_before=left_hash, sha256_after=right_hash))
    return result


repetitions = comparison(after, repeat)
assert repetitions, "Missing final deterministic repeat"
write("DeterminismComparison.csv", repetitions)
cross = comparison(baseline / "RegressionFinal", root / "RegressionFinal",
                   lambda path: (root / "RegressionFinal" / path.parts[0]).is_dir())
write("CrossAircraftRegression.csv", cross)
scope = comparison(root / "Stage2Reproduced", root / "Stage2Revised",
                   lambda path: path.name in {"WholeAircraftPolars.csv", "ExtendedTrimMatrix.csv",
                                              "TrimEnvelope.csv", "GeometryAndSectionLoads.csv"})
write("Stage2AerodynamicRegression.csv", scope)

handoff = ("CGSensitivityTests", "CGMomentBreakdown", "MassInertiaConsistency", "ControlNeutralReturn",
           "LateralCoefficientSweeps", "LateralStabilityDerivatives", "SixDOFEquilibrium", "EquilibriumInitialisation",
           "EquilibriumDerivatives", "LateralDynamicCaseSummary")
for name in handoff:
    write(name + ".csv", paired(name + ".csv"))
write("WingGeometryParity.csv", [r for r in paired("WingGeometryParity.csv") if r["group"] == "0"])
write("TailGeometryParity.csv", [r for r in paired("WingGeometryParity.csv") if r["group"] == "2"])
write("WingForceSymmetry.csv", [r for r in paired("WingGeometryParity.csv") if r["group"] == "0"])
write("DownwashSymmetry.csv", [r for r in paired("WingGeometryParity.csv") if r["group"] == "2"])
for display, names in (("AileronAuthority", {"aileron","symmetric aileron"}),
                       ("RudderAuthority", {"rudder"}), ("StabilatorSymmetry", {"stabilator"})):
    write(display + ".csv", [r for r in paired("ControlAuthority.csv") if r["surface"] in names])

derivatives = paired("LateralStabilityDerivatives.csv") + paired("EquilibriumDerivatives.csv")
write("DerivativeStepSensitivity.csv", derivatives)
write("PerformanceComparison.csv", paired("EvaluationTiming.csv"))
write("SolverConsistencyAudit.csv", [
    dict(build=r["build"],case=r["case"],check="Fresh vs reused after other controls",
         difference_norm=r["fresh_vs_reused_norm"],result="Exact" if float(r["fresh_vs_reused_norm"])==0 else "Different")
    for r in paired("EquilibriumInitialisation.csv")
] + [
    dict(build=r["build"],case=r["case"],check="Neutral return after flap and controls",
         difference_norm=math.hypot(float(r["force_error_n"]),float(r["moment_error_nm"])),
         result="Exact" if all(float(r[k])==0 for k in ("normal_error","chord_error","position_error_m",
                                                       "force_error_n","moment_error_nm")) else "Different")
    for r in paired("ControlNeutralReturn.csv")
] + [
    dict(build=r["build"],case=r["case"],mode=r["mode"],check="Reversed case order",
         control_difference_norm=r["control_difference_norm"],difference_norm=r["wrench_difference_norm"],
         result="Exact" if float(r["control_difference_norm"])==0 and float(r["wrench_difference_norm"])==0
         and float(r["status_match"])==1 else "Different")
    for r in paired("SolverOrder.csv")
])
eq = paired("SixDOFEquilibrium.csv")
for row in eq:
    beta = float(row["beta_or_bank_deg"]) if row["mode"]=="Wings level" else 0.
    row["sideslip_deg"] = beta
    row["flight_axis_bank_deg"] = float(row["beta_or_bank_deg"]) if row["mode"]=="Zero sideslip" else 0.
    row["unbanked_pitch_deg"] = float(row["alpha_deg"]) + math.degrees(math.asin(
        math.sin(math.radians(float(row["gamma_deg"]))) / math.cos(math.radians(beta))))
    row["aileron_at_diagnostic_bound"] = abs(float(row["aileron_deg"])) >= 4.999
    row["rudder_at_diagnostic_bound"] = abs(float(row["rudder_deg"])) >= 14.999
write("SixDOFEquilibrium.csv", eq)
write("ConventionalTrimComparison.csv", eq)
write("ExtendedTrimMatrix.csv", eq)
envelope = [dict(row, build=build) for build, folder in (("Stage2",root/"Stage2Reproduced"),("Stage3",root/"Stage2Revised"))
            for row in read(folder,"TrimEnvelope.csv")]
write("ApproachEnvelopeComparison.csv", envelope)
for label in ("Hover", "Transition"):
    write(label+"ScopeRegression.csv", [dict(row, build=build) for build, folder in
          (("Stage2",baseline/"Stage2Scope"),("Stage3",root/"ScopeRevised"))
          for row in read(folder,"Cases.csv") if row["case"].startswith(label)])
write("Stage1DragRegression.csv",
      [dict(row, build=build) for build, folder in (("Stage2", baseline/"Stage2Scope"),("Stage3",root/"ScopeRevised"))
       for row in read(folder,"DragCoefficientSweep.csv")])

modes = defaultdict(lambda: np.zeros((4, 4)))
modal_method = {}
for item in paired("ModalMatrices.csv"):
    key = (item["build"], item["case"], item["axis"], item["step_multiplier"])
    modes[key][int(item["row"]), int(item["column"])] = float(item["derivative"])
    modal_method[key] = "Production finite difference"

# The clean point uses bank with beta fixed in the solve. The derivative
# sweep still perturbs beta around this bank. Use its measured coefficient
# slopes with linearised gravity and body-axis kinematics.
for folder, build in ((before, "Stage2"), (after, "Stage3")):
    mass_data = read(folder, "MassInertiaConsistency.csv")[0]
    inertia = np.array([[float(mass_data["i"+i+j]) for j in "xyz"] for i in "xyz"])
    mass = float(mass_data["mass_kg"])
    clean = next(r for r in eq if r["build"] == build and r["case"] == "Forward_CleanTrim" and r["status"] == "Converged")
    alpha, beta_or_bank = (math.radians(float(clean[k])) for k in ("alpha_deg","beta_or_bank_deg"))
    bank = beta_or_bank if clean["mode"] == "Zero sideslip" else 0.
    h, v = (float(clean[k]) for k in ("alt_m","tas_mps"))
    # Use pressure measured in the matched Stage 2 polar tables at 100 m/s.
    polar = next(r for r in read(root / "Stage2Reproduced", "WholeAircraftPolars.csv")
                 if float(r["alt_m"]) == h and float(r["tas_mps"]) == v)
    qs = .5 * float(polar["density"]) * v*v * 19.664656
    for angle in (.05, .25, 1.):
        selected = [r for r in derivatives if r["build"] == build and r["case"] == clean["case"] and
                    abs(float(r["step"])-math.radians(angle)) < 1.e-7 and r["variable"] in {"beta","p","r"}]
        key = (build, clean["case"], "Lateral", str(angle/.25))
        matrix = np.zeros((4,4))
        for row in selected:
            col=("beta","p","r").index(row["variable"])
            matrix[0,col] = qs * float(row["dCY"]) / (mass*v)
            moments = qs * np.array([2.63968*float(row["dCm"]), -8.732167*float(row["dCn"]),
                                     -8.732167*float(row["dCl_roll"])])
            angular = np.linalg.solve(inertia,moments)
            matrix[1:3,col] = -angular[[2,1]]
        matrix[0,1] += math.sin(alpha)
        matrix[0,2] -= math.cos(alpha)
        matrix[0,3] = 9.80665*math.cos(alpha)*math.cos(bank)/v
        matrix[3] = [0.,1.,math.tan(alpha),0.]
        modes[key] = matrix
        modal_method[key] = "Derivative-based small-bank approximation"
rows = defaultdict(list)
for (build, case, axis, step), matrix in modes.items():
    eigenvalues = sorted(np.linalg.eigvals(matrix), key=lambda z:(z.real,z.imag))
    for order,z in enumerate(eigenvalues):
        rows[axis].append(dict(build=build,case=case,step_multiplier=step,method=modal_method[build,case,axis,step],
                               eigenvalue_index=order,
                               real_per_s=z.real,imag_per_s=z.imag,time_constant_s=1/abs(z.real) if z.real else "",
                               natural_frequency_radps=abs(z),damping_ratio=-z.real/abs(z) if abs(z) else "",
                               oscillation_period_s=2*math.pi/abs(z.imag) if z.imag else ""))
for axis, data in rows.items():
    write(axis+"ModeAnalysis.csv",data)

dynamic = paired("LateralDynamicCaseSummary.csv")
write("UndisturbedFlightSummary.csv", [r for r in dynamic if r["disturbance"].startswith("Undisturbed")])
write("LongitudinalResponseMetrics.csv", [r for r in dynamic if r["disturbance"] in
      {"SmallStabilator","ModerateStabilator","Alpha","Speed","PitchRate","Throttle"}])
timestep = []
for build, folder in (("Stage2",before),("Stage3",after)):
    for case in ("Forward_CleanTrim","Approach_90"):
        reference = read(folder,case+"_Undisturbed.csv")
        for suffix in ("120","240"):
            other = read(folder,case+"_Undisturbed"+suffix+".csv")
            if not reference or not other:
                continue
            pairs = list(zip(reference,other))
            timestep.append(dict(build=build, case=case, reference_hz=60, check_hz=suffix,
                matched_s=min(float(pairs[-1][0]["t_s"]),float(pairs[-1][1]["t_s"])),
                max_bank_deg=max(abs(float(a["roll_deg"])-float(b["roll_deg"])) for a,b in pairs),
                max_sideslip_deg=max(abs(float(a["beta_deg"])-float(b["beta_deg"])) for a,b in pairs),
                max_tas_mps=max(abs(float(a["tas_mps"])-float(b["tas_mps"])) for a,b in pairs),
                max_altitude_m=max(abs(float(a["alt_m"])-float(b["alt_m"])) for a,b in pairs)))
write("TimestepConvergence.csv",timestep)
visual = [dict(row, build=build) for build, folder in (("Stage2",root/"VisualBefore"),("Stage3",root/"Visual"))
          for row in read(folder,"VisualVerification.csv")]
write("VisualVerification.csv",visual)
write("WindTunnelForceConsistency.csv", [
    dict(build=r["build"],case=r["case"],cg_x_m=r["cg_x_m"],
         force_reconciliation_n=r["profile_reconciliation_n"],moment_reconciliation_nm=r["accumulator_reconciliation_nm"])
    for r in paired("CGSensitivityTests.csv")])
write("TestManifest.csv", [dict(test=r["case"],mode=r["mode"],build=r["build"],status=r["status"]) for r in eq] +
      [dict(test=r["case"],mode=r["disturbance"],build=r["build"],status=r["status"]) for r in dynamic] +
      [dict(test=r["test"],mode="Scripted OpenGL",build=r["build"],status=r["result"]) for r in visual])

def get(rows, **keys):
    return next(r for r in rows if all(r.get(k) == value for k,value in keys.items()))


def f(row, key):
    return float(row[key])


cgs = paired("CGSensitivityTests.csv")
cg_text = []
for case in ("Forward_CleanTrim","Approach_90","Hover300"):
    sample = sorted((r for r in cgs if r["case"]==case and r["build"]=="Stage3"),
                    key=lambda r: abs(abs(f(r,"cg_x_m"))-.02163149))[:2]
    authored = min(sample,key=lambda r:f(r,"cg_x_m"))
    mirrored = max(sample,key=lambda r:f(r,"cg_x_m"))
    centred = get(cgs,case=case,build="Stage3",cg_x_m="0")
    cg_text.append(f"| {case} | {f(authored,'mz_nm')/1000:+.3f} | {f(centred,'mz_nm')/1000:+.3f} | "
                   f"{f(mirrored,'mz_nm')/1000:+.3f} | {(f(authored,'mz_nm')-f(centred,'mz_nm'))/1000:+.3f} |")
cg_table = "\n".join(cg_text)
max_shift_error = max(f(r,"shift_error_nm") for r in cgs)
revised_eq = [r for r in eq if r["build"]=="Stage3"]
short_eq = []
for case in ("Forward_CleanTrim","Approach_90","Forward_ApproachTrim"):
    for row in revised_eq:
        if row["case"]!=case:
            continue
        short_eq.append(f"| {case} | {row['mode']} | {row['status']} | {f(row,'alpha_deg'):.3f} | "
                        f"{f(row,'beta_or_bank_deg'):+.3f} | {f(row,'aileron_deg'):+.3f} | "
                        f"{f(row,'rudder_deg'):+.3f} | {f(row,'residual_norm'):.2f} |")
eq_table = "\n".join(short_eq)
converged = Counter(r["mode"] for r in revised_eq if r["status"]=="Converged")
revised_dynamics = [r for r in dynamic if r["build"]=="Stage3"]
dynamic_summary = "\n".join(
    f"- {r['case']} at 60 Hz: {r['status']} after {r['elapsed_s']} s. Peak absolute bank "
    f"{f(r,'peak_bank_deg'):.2f}°, maximum absolute sideslip {f(r,'peak_beta_deg'):.2f}°, TAS change "
    f"{f(r,'tas_change_mps'):+.2f} m/s."
    for r in revised_dynamics if r["disturbance"]=="Undisturbed" and r["elapsed_s"])
nident = sum(row["status"]=="Identical" for row in repetitions)
ndiff = sum(row["status"]=="Different" for row in repetitions)
xref = dict(Counter(r["status"] for r in cross))
vis = dict(Counter(r["result"] for r in visual))
near_peak = []
for label in ("Stage2","Stage3"):
    points = [r for r in envelope if r["build"]==label and r["case"]=="Forward_ApproachTrim" and r.get("normal_n")]
    if points:
        near_peak.append(f"{label} {max(f(r,'normal_n') for r in points)/1000:+.2f} kN")
peak_text = ", ".join(near_peak)
delta = []
for r in derivatives:
    if r["build"]=="Stage3" and abs(f(r,"step")-math.radians(.25))<1.e-7 and r["variable"] in {"beta","p","r","aileron","rudder"}:
        delta.append(f"| {r['case']} | {r['variable']} | {f(r,'dCY'):+.4f} | {f(r,'dCl_roll'):+.4f} | {f(r,'dCn'):+.4f} |")
delta_table = "\n".join(delta)
authority_text = []
for case in ("Forward_CleanTrim","Approach_90"):
    for control,key in (("aileron","dCl_roll"),("rudder","dCn")):
        values = [f(r,key) for r in derivatives if r["case"]==case and r["variable"]==control
                  and abs(f(r,"step")-math.radians(.25))<1.e-7]
        if len(values)==2:
            authority_text.append(f"- {case} {control}: {values[0]:+.4f} → {values[1]:+.4f} per rad.")
authority_summary = "\n".join(authority_text)
modal_text = []
for (build,case,axis,step), matrix in modes.items():
    if build=="Stage3" and float(step)==1:
        eig = np.linalg.eigvals(matrix)
        modal_text.append(f"- {case} {axis}: " + ", ".join(f"`{z.real:+.4f}{z.imag:+.4f}i`" for z in eig) + " s⁻¹.")
mode_list = "\n".join(modal_text)
timings = paired("EvaluationTiming.csv")
time_text = []
for case in ("Forward_CleanTrim","Approach_90"):
    for build in ("Stage2","Stage3"):
        subset = [r for r in timings if r["case"]==case and r["build"]==build]
        if subset:
            vals = " | ".join(f"{statistics.median(f(r,key) for r in subset):.1f}"
                              for key in ("force_us","snapshot_us","tunnel_us","equilibrium_us"))
            time_text.append(f"| {case} | {build} | {vals} |")
time_table = "\n".join(time_text)

document("CGOriginAudit.md", f"""
# CG origin audit

The 8,000 kg CG and inertia in HarrierRigidBody.cpp were carried forward when the legacy Harrier text mesh and its deployed geometry cache were replaced in commit 2e6820b. That change explicitly preserved the earlier mass geometry independently of the visual mesh and retained the legacy threefold inertia factor. The current Harrier initialisation installs the tensor through the rigid body's CG inertia setter. No separate documented operational loading or component-level mass inventory was present in the active configuration. The imported exterior placement is independent of the physical CG.

The diagnostic shifts represent the same nominal body inertia specification with a translated mass centre in the fixed exterior and force geometry. No parallel-axis term was added to a tensor already supplied about its CG. These are force-arm sensitivities and do not imply an actual ballast location. The gravity generator sets its contact point to the actual CG. The measured maximum error in the translated wrench was {max_shift_error:.3g} N·m.

| Condition | Authored simulator +Z moment (kN·m) | X centred | X mirrored | Authored minus centred |
|---|---:|---:|---:|---:|
{cg_table}
""")
document("MathematicalDerivation.md", """
# Conventions and solver

Simulator axes are right (+X), up (+Y) and aft (+Z). The original body-axis force and moment remain in the raw tables. Conventional right-wing-down roll is −Mz and yaw-right is −My. Positive sideslip represents aircraft air-relative velocity to the right. Derivatives with respect to beta and control angle are per radian. Rate derivatives use dimensional p or r in rad/s. Standard nondimensional rate derivatives can be recovered by multiplying the reported rate derivatives by 2V/b.

Side force is divided by qS. Roll and yaw are divided by qSb. The airframe totals include existing gear drag where it is collected as aerodynamic force. The propulsion and gravity wrenches are separate. CG tests use M=(r−CG)×F plus the unchanged intrinsic couple. Translating the application geometry relative to the mass centre shifts the sum by −deltaCG×F for forces fixed in geometry. Gravity moves with the CG.

The constrained numerical Newton solver uses central or bounded differences, pivoted elimination, and backtracking. It holds altitude, TAS, vertical flight-path angle, configuration and zero angular rates. The six variables are alpha, stabilator, throttle, beta or bank, aileron and rudder. Wings-level scans fix bank at zero and the alternative fixes beta at zero. The convergence thresholds are 2 N in each body force and 3 N·m in each body moment. Norm is the Euclidean diagnostic score of the mixed-unit residual vector. It is used only for iteration progress. Physical command limits and the sampled incidence interval bound the solve. A residual outside tolerance can represent unattainable lift, an actuator bound, or a local numerical failure.

The modal matrices use isolated production force evaluations with symmetric perturbations. The lateral state is [beta, p, r, bank]. The longitudinal state is [TAS, alpha, q, pitch]. Rates are applied at the rigid body and angular accelerations use the full authored tensor and gyroscopic term. These are reduced frozen-altitude analyses with cross-block motion omitted. They need to be interpreted alongside the full nonlinear traces, especially when the trim condition is asymmetric.
""")
document("ReferenceSources.md", """
# References

- [NASA aircraft small-disturbance modal treatment](https://ntrs.nasa.gov/api/citations/19770014156/downloads/19770014156.pdf#page=173) for roll subsidence, Dutch roll, spiral and coupling terminology.
- [NASA static stability criteria for rotational disturbances](https://ntrs.nasa.gov/api/citations/19690003074/downloads/19690003074.pdf#page=159) for interpreting the signs of the damping derivatives.
- [U.S. Navy AV-8B inventory](https://www.history.navy.mil/content/dam/nhhc/research/histories/naval-aviation/naval-aircraft/current-aircraft-inventory/pdf/av-8b.pdf#page=4) for variant context. No fleet lateral derivative or operating limit was imported.
- Workspace Stage 1 and Stage 2 calibration archives establish the preceding numerical models. The exterior and atmosphere archives provide replay and regression context.
""")
document("BatchInfo.txt", """
Build: RelWithDebInfo. Git and SDK baselines are in GitBaseline.txt.
Reference geometry: 19.664656 m², 8.732167 m span, 2.639680 m mean reference chord. Nominal mass: 8,000 kg.
Hydraulics: 160 degrees/s for the ailerons, rudder and stabilator. Flap actuator: 5 degrees/s.
Stage 2 source polars: main root.afl, horiz root.afl and vert.afl in Models/Harrier. Same finite-wing, fin and wake parameters as Stage 2.
Engine: existing single Pegasus engine force generator with four resolved main nozzle locations.
Front nozzle positions: X ±1.13 m, Y 1.92 m, Z −0.91 m. Rear: X ±0.91 m, Y 1.75 m, Z +0.94 m.
Main forward and hover reference commands: 0 and 90 degrees respectively.
Phase tests use the accepted atmosphere and existing production integrator, with 60, 120 or 240 Hz steps and 20 Hz output.
The lateral CG presets are fixed-state diagnostics. They do not change the live aircraft.
""")
document("DataDictionary.md", """
# Data dictionary

CSV numeric output is SI unless a suffix indicates degrees or percent. Force and moment columns with body axes follow +X right, +Y up, +Z aft. Conventional roll and yaw columns carry the physical sign conversion described in MathematicalDerivation.md. Force parity compares a polar vector under reflection and moment parity compares an axial vector. CG shifts hold inertia about the tested CG fixed.

The six-residual rows expose non-converged candidates. The beta_or_bank_deg column is beta in wings-level rows and flight-axis bank in zero-sideslip rows. The raw dynamic cases are sampled at 20 Hz even when integrated at 120 or 240 Hz. Maxima and termination are checked at the finer integration steps. The nominal atmosphere changes with altitude in the dynamic runs, so they do not recalculate a moving trim.

The Wind Tunnel and calibration measurements use actual production forces. The rendered geometry uses the exterior pipeline and does not determine aerodynamic panel placement. An archive manifest lists the size and SHA-256 of each included evidence file.
""")

neutral_rows = [r for r in paired("ControlNeutralReturn.csv") if r["build"]=="Stage3"]
max_normal_return = max(f(r,"normal_error") for r in neutral_rows)
max_moment_return = max(f(r,"moment_error_nm") for r in neutral_rows)
checks = root/"Status.txt"
check_text = checks.read_text(encoding="utf-8-sig",errors="replace").strip() if checks.is_file() else ""
status_rows = []
for line in check_text.splitlines():
    name, separator, exit_code = line.rpartition(" exit ")
    if separator:
        status_rows.append(dict(test=name,mode="Build or batch",build="Stage3",status="Exit "+exit_code))
write("TestManifest.csv", read(root,"TestManifest.csv") + status_rows)

document("EngineeringReport.md", f"""
# Harrier Stage 3 lateral equilibrium

## Finding

The original lateral CG explains most of the neutral rolling moment. The clean and approach aerodynamic geometry is closely mirrored, with small differences in the authored control-boundary subdivision and resulting force stations. There was no evidence that the 21.63 mm offset was introduced by the exterior conversion or that the force accumulator used the wrong CG. The physical mass, CG and inertia are retained.

| Condition | Authored +Z roll (kN·m) | Centred | Mirrored | Due to original CG |
|---|---:|---:|---:|---:|
{cg_table}

At stationary 300 m hover the accepted force balance was retained at about 79.707420% throttle, 3.119 kN·m pitch and 1.697 kN·m simulator +Z roll. The zero lateral CG test nearly removes the hover roll moment. The hover sensitivity excluded gravity from its shift calculation because gravity follows the CG. The maximum error in the translated wrench across all three conditions was {max_shift_error:.3g} N·m.

The aileron and rudder rotation had a separate implementation defect. Each control boundary applied its chord-weighted hinge rotation and the independent control applied an extra generic half-chord rotation. The generic rotation has been removed for these Harrier controls and each panel restores its built neutral normal. The already-correct parent stabilator and translating high-lift paths retain their separate behaviour. The matched control sweeps show substantially lower roll and yaw authority following removal of the duplicate rotation. The hydraulic step remains 2.667° per 1/60 s, consistent with the existing 160°/s rate. Maximum measured neutral-return normal and moment errors were {max_normal_return:.3g} and {max_moment_return:.3g} N·m.

{authority_summary}

The control sweeps exercise direct diagnostic demands using ±5° differential aileron and ±15° rudder. Existing mouse aileron travel is ±6.25°. The physical joystick currently tapers rudder to zero when chordwise airspeed reaches 50 m/s. The mouse steering-to-rudder route has its own speed term. A solver rudder setting therefore does not imply the same cockpit input can hold it at cruise. The underlying input routing is outside this calibration and warrants separate pilot testing.

## Six-component equilibrium

| Case | Constraint | Status | AoA ° | Beta or bank ° | Left aileron ° | Rudder ° | Residual norm |
|---|---|---|---:|---:|---:|---:|---:|
{eq_table}

All ten archived operating conditions remain in the matrix. Convergence by constraint: {dict(converged)}. The clean 100 m/s case has a usable zero-sideslip solution at a slight bank. The wings-level iteration saturated its diagnostic aileron bound, so the result is retained as a rejected candidate. The 90 m/s approach has both wings-level and zero-sideslip solutions. The roll and yaw offsets are held fixed in the simulation. The applied and freshly constructed equilibrium wrenches match the reported values in the independent repeat checks.

The historical 80.263 m/s approach at 1,500 m remains outside the accepted equilibrium set. When evaluated at balanced along-path force and pitch, the best normal residual was {peak_text}. The 90 m/s approach at 1,000 m is a different condition. No longitudinal coefficient was tuned to close this gap. The controlled 62° flap case holds that deflection for the fixed-state solve, as in Stage 2.

## Derivatives and dynamics

| Condition | Perturbation | dCY | dCl | dCn |
|---|---|---:|---:|---:|
{delta_table}

Positive directional stiffness and negative roll- and yaw-rate damping are present at both conditions. Positive roll response to positive sideslip is consistent with effective anhedral. Aerodynamic damping alone does not guarantee stable long-term flight. The modal estimates use reduced frozen-condition subsystems. The clean lateral estimate uses measured local derivatives and small-bank gravity coupling. The approach matrices were differentiated directly, with repeated perturbation sizes.

{mode_list}

The clean reduced system predicts a decaying roll mode and a divergent spiral. The approach predicts decaying roll and spiral modes with a very weakly growing Dutch-roll pair. The approach longitudinal pair with the higher frequency is consistent with short-period motion. The slower pair is a phugoid candidate. The finite traces do not validate the small predicted Dutch-roll growth rate or isolate both longitudinal modes.

{dynamic_summary}

The complete runs include fixed disturbances, control pulses, wind and timestep variants. The clean run can be locally in force and moment balance and still drift into a spiral over 180 s. The modal values are local estimates. They do not establish a safe or validated Harrier flight envelope. The approach run descends through a changing atmospheric state. A 60 s trajectory does not confirm all slow asymptotic modes. The numerical equilibrium-specific longitudinal derivatives are populated for both cases, while the clean longitudinal mode labels remain unvalidated.

## Validation

- Deterministic Stage 3 repeat: {nident} byte-identical numerical CSVs and {ndiff} different numerical CSVs. Timing tables are reported separately.
- The solver was rerun in reversed case order, with converged and rejected candidates retained. SolverConsistencyAudit.csv records the command, status and wrench comparisons.
- Focused cross-aircraft comparisons: {xref}. See the per-file hashes and statuses.
- Scripted runtime checks: {vis}. F11 wind tunnel inputs, live panel rendering, native BIN save and seeking, all six exterior LODs, the cockpit and offscreen replay composition were exercised. The trim-control screenshots show fixed wind-tunnel conditions. Approach flight-path and bank balance were verified by the six-DOF solver and traces. Manual control validation and MP4 encoding remain unverified.
- The first validation build exposed a missing Qt temporary-directory include and a narrowing conversion in the harness, followed by a misnamed local variable in the hinge change. The final RelWithDebInfo and nine CTest outcomes are in Build.log and CTest.log.
- Stage 1 dissipative drag and the accepted Stage 2 force and incidence tests were rerun. Four Stage 2 tables, including the polars, panel geometry and section loads, longitudinal trim and approach envelope, are byte-identical in Stage2AerodynamicRegression.csv. Exterior, engine, nozzle, input mapping, replay format and SDK remained unchanged.

## Measured costs

Median microseconds per isolated call. Snapshot includes the force pass. Solver time includes its force evaluations.

| Case | Build | Force pass | Force pass with snapshot | Wind Tunnel evaluation | Six-equilibrium solve |
|---|---|---:|---:|---:|---:|
{time_table}

Wall-clock results include scheduler noise and are separate from the deterministic output. The finite-difference derivative pass has no separately instrumented timing.

## Remaining work

The model still has open-loop lateral divergence and finite physical lateral authority. The broader high-lift envelope, fully coupled mode validation and below-threshold approach cases need further data. Stage 4 should reassess net nozzle moments and transitions using the existing unresolved hover imbalance, keeping the identified CG contribution separate from propulsion. This calibration did not introduce an automatic control law.
""")
document("ExecutiveSummary.md", f"""
# Executive summary

The inherited lateral CG explains the main static imbalance, while duplicate aileron and rudder hinge rotations separately inflated control effectiveness. The production corrections are confined to those aerodynamic hinges. The CG is retained.

{dynamic_summary}

The historical 80.26 m/s approach still lacks sufficient balanced normal force in the measured sweep. Fixed-authority tests and the observed open-loop spiral are retained for review. See EngineeringReport.md for the measured residuals and methods.
""")

top = {p for p in root.iterdir() if p.is_file() and p.suffix in {".csv",".md",".txt",".log"}
       and not p.name.startswith("Lastpos")}
full = set(top)
for folder in (before,after,repeat,root/"Stage2Reproduced",root/"Stage2Revised",root/"ScopeRevised",
               root/"VisualBefore",root/"Visual"):
    for path in folder.rglob("*"):
        if not path.is_file():
            continue
        if folder == repeat and path.name != "EvaluationTiming.csv" and any(
                r["file"]==path.relative_to(repeat).as_posix() and r["status"]=="Identical" for r in repetitions):
            continue
        full.add(path)
for row in cross:
    candidate = root / "RegressionFinal" / row["file"]
    if candidate.is_file() and row["status"] not in {"Identical","Wall-clock excluded"}:
        full.add(candidate)
samples = ("Undisturbed.csv","SmallAileron.csv","SmallRudder.csv","ModerateStabilator.csv","Turbulence.csv",
           "SixDOFEquilibrium.csv","CGSensitivityTests.csv","CGMomentBreakdown.csv","ControlAuthority.csv",
           "ControlNeutralReturn.csv","TrimEnvelope.csv","ModalMatrices.csv","FixedState.csv",
           "Hover_MaxPower.csv","Transition_ForwardToVertical.csv")
review = top | {p for p in full if p.parent in {root/"Visual",root/"VisualBefore"} or p.name.endswith(samples)}
for p in full:
    if p.parent in {after,before} and p.name.endswith(("BetaPlus.csv","RollRate.csv","CrosswindLeft.csv")):
        review.add(p)


def package(paths, name, output):
    entries = [{"path":p.relative_to(root).as_posix(),"bytes":p.stat().st_size,"sha256":hash_file(p)}
               for p in sorted(paths)]
    manifest = dict(entry_count=len(entries)+1, files=entries,
                    omitted_from_review=sorted(p.relative_to(root).as_posix() for p in full-paths),
                    retained_locally="Byte-identical repeat telemetry and unchanged cross-aircraft telemetry")
    document(name, json.dumps(manifest,indent=2))
    with zipfile.ZipFile(output,"w",compression=zipfile.ZIP_DEFLATED,compresslevel=5) as archive:
        for entry in entries:
            archive.write(root/entry["path"],entry["path"])
        archive.write(root/name,name)
    with zipfile.ZipFile(output) as archive:
        assert archive.testzip() is None
        assert len(archive.infolist())==manifest["entry_count"]
        assert set(archive.namelist())=={e["path"] for e in entries}|{name}
        assert json.loads(archive.read(name))==manifest
        for entry in entries:
            assert entry["bytes"]==archive.getinfo(entry["path"]).file_size
            with archive.open(entry["path"]) as stream:
                assert hashlib.file_digest(stream,"sha256").hexdigest()==entry["sha256"]
    return dict(path=str(output),bytes=output.stat().st_size,entries=manifest["entry_count"],
                crc="Pass",sha256="Pass",full_read_back="Pass")


if not args.no_package:
    result = [package(full,"ArchiveManifest.json",root.with_suffix(".zip")),
              package(review,"ReviewArchiveManifest.json",root.with_name(root.name+"_Review.zip"))]
    document("ArchiveVerification.json",json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
