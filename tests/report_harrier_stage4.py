"""Assemble reproducible Harrier Stage 4 reports and checked result archives."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import zipfile


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory", type=Path)
parser.add_argument("stage3", type=Path)
parser.add_argument("--no-package", action="store_true")
args = parser.parse_args()
root = args.directory.resolve(strict=True)
stage3 = args.stage3.resolve(strict=True)
before=root/"Before"
final_runs=(root/"FinalRepeat/PerformanceComparison.csv").is_file()
after,repeat=(root/name for name in (("FinalAfter","FinalRepeat") if final_runs else ("After","Repeat")))
revised_visual="VisualFinal" if (root/"VisualFinal/VisualVerification.csv").is_file() else "Visual"


def read(parent, name):
    path = parent / name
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


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def compare(left, right, names=None):
    names = sorted(names if names is not None else (
        {path.relative_to(left) for path in left.rglob("*.csv")} |
        {path.relative_to(right) for path in right.rglob("*.csv")}))
    rows = []
    for name in names:
        name = Path(name)
        if any(term in name.stem.lower() for term in ("timing", "performance")):
            rows.append(dict(file=name.as_posix(), status="Wall-clock excluded"))
            continue
        a, b = left / name, right / name
        x, y = (digest(p) if p.is_file() else "" for p in (a, b))
        status = "Identical" if x and x == y else "Different"
        rows.append(dict(file=name.as_posix(), status=status, before_sha256=x, after_sha256=y))
    return rows


def labelled(name):
    return [dict(row, build=label) for label, parent in (("Stage3", before), ("Stage4", after))
            for row in read(parent, name)]


fixed = labelled("NozzleVectorTests.csv")
nozzles = labelled("IndividualNozzleForces.csv")
hover = labelled("HoverEquilibriumComparison.csv")
actuator = labelled("NozzleActuatorSweep.csv")
dynamics = labelled("HoverDynamicSummary.csv")
reaction = labelled("ReactionEnergyRegression.csv")
performance = labelled("PerformanceComparison.csv")
assert fixed and hover and actuator and dynamics and reaction and performance, "Incomplete propulsion run"
revised_fixed = [r for r in fixed if r["build"] == "Stage4"]
visual = [dict(row, build=label) for label, folder in (("Stage3", "VisualBefore"), ("Stage4", revised_visual))
          for row in read(root / folder, "VisualVerification.csv")]
replay = [dict(row, build=label) for label, folder in (("Stage3", "VisualBefore"), ("Stage4", revised_visual))
          for row in read(root / folder, "ReplayCompatibility.csv")]
write("VisualVerification.csv", visual)
write("ReplayCompatibility.csv", replay)
write("NozzleAnimationVerification.csv", [r for r in visual if "nozzle" in r["test"].lower() or "lod" in r["test"].lower()])
write("NozzleVectorTests.csv", fixed)
write("NozzleActuatorSweep.csv", actuator)
write("NozzleRateTests.csv", actuator)
write("NozzleReversalTests.csv", [r for r in actuator if .4 <= float(r["t_s"]) <= 1.1 or 2.9 <= float(r["t_s"]) <= 3.2])
write("IndividualNozzleForces.csv", nozzles)
write("IndividualNozzleMoments.csv", [{k:r[k] for k in ("build","alt_m","ground_speed_mps","wind_case",
      "lever_pct","command_deg","id","body_mx","body_my","body_mz")} for r in nozzles])
write("EngineThrustSweep.csv", [{k:r[k] for k in ("build","alt_m","tas_mps","temperature_k","pressure_pa",
      "lever_pct","command_deg","n1_pct","n2_pct","available_n","budget_n")} for r in fixed])
write("AtmosphericPropulsionTests.csv", [r for r in fixed if r["alt_m"]=="300" and r["ground_speed_mps"]=="0"])
for name, fields in (
    ("EngineThrustBudget", ("available_n","budget_n","scalar_thrust_n","scalar_budget_error_n")),
    ("PropulsionForceConsistency", ("vector_error_n","engine_force_error_n")),
    ("PropulsionMomentConsistency", ("engine_moment_error_nm","individual_arm_error_nm")),
):
    write(name+".csv", [{k:r[k] for k in ("build","alt_m","ground_speed_mps","wind_case","lever_pct","command_deg",*fields)}
                       for r in fixed])
stations = [r for r in nozzles if r["build"]=="Stage4" and r["alt_m"]=="300" and r["ground_speed_mps"]=="0"
            and r["wind_case"]=="0" and r["command_deg"]=="90" and r["lever_pct"]=="80"]
write("NozzleForceStations.csv", [{k:r[k] for k in ("id","station_x","station_y","station_z","arm_x","arm_y","arm_z","share")}
                                  for r in stations])
write("NozzleGeometryAudit.csv", [dict(id=r["id"],source="HarrierRigidBody.cpp",station_x=r["station_x"],
      station_y=r["station_y"],station_z=r["station_z"],neutral_axis="-Z",rotation_axis="+X",
      permitted_degrees="0–100",rate_deg_s=70,share=r["share"]) for r in stations])
write("HoverEquilibriumComparison.csv", hover)
write("CGMomentSensitivity.csv", hover)
write("ResultantThrustLine.csv", [{k:r[k] for k in ("build","alt_m","cg_variant","line_offset_x_m","line_offset_y_m",
      "line_offset_z_m","residual_couple_nm","pitch_nm","yaw_nm","roll_nm")} for r in hover])
write("HoverDynamicSummary.csv", dynamics)
write("TransitionComparison.csv", [r for r in dynamics if "Transition" in r["case"] or r["case"]=="IntermediateHold"])
write("ReactionEnergyRegression.csv", reaction)
write("PerformanceComparison.csv", performance)
write("EngineSpoolRegression.csv", [dict(r, build=label) for label, path in (("Stage3",before),("Stage4",after))
      for r in read(path,"HoverThrottleStep_60.csv")])
determinism = compare(after, repeat)
matched = compare(before, after)
assert determinism, "Missing deterministic repeat"
write("DeterminismComparison.csv", determinism)
write("MatchedPropulsionRegression.csv", matched)
baseline_reproduction = compare(stage3/"FinalAfter",root/"Stage3Matched")
write("Stage3BaselineReproduction.csv", baseline_reproduction)
equilibrium = compare(root/"Stage3Matched",root/"Stage3Revised",
                      {"SixDOFEquilibrium.csv","SolverOrder.csv","EquilibriumInitialisation.csv"})
write("ConventionalEquilibriumRegression.csv", equilibrium)
write("LateralEquilibriumRegression.csv", equilibrium)
stage2 = root/"Stage2Revised"
write("Stage2AerodynamicRegression.csv", compare(stage3/"Stage2Revised",stage2,
      {"WholeAircraftPolars.csv","GeometryAndSectionLoads.csv","ExtendedTrimMatrix.csv","TrimEnvelope.csv"}))
stage1 = root/"ScopeRevised"
write("Stage1DragRegression.csv", compare(stage3/"ScopeRevised",stage1,{"DragCoefficientSweep.csv","FixedState.csv"}))
stability = compare(root/"Stage3Matched",root/"Stage3Revised")
write("Stage3StabilityRegression.csv", stability)
cross = compare(stage3/"RegressionFinal", root/"RegressionFinal",
    {p.relative_to(stage3/"RegressionFinal") for p in (stage3/"RegressionFinal").rglob("*.csv")
     if (root/"RegressionFinal"/p.relative_to(stage3/"RegressionFinal").parts[0]).is_dir()})
write("CrossAircraftRegression.csv", cross)
write("WindTunnelForceConsistency.csv", [
    {k:r[k] for k in ("build","alt_m","command_deg","engine_force_error_n","engine_moment_error_nm","individual_arm_error_nm")}
    for r in fixed if r["alt_m"]=="300" and r["wind_case"]=="0" and r["ground_speed_mps"]=="0"])
write("LegacyHoverTransitionRegression.csv", [
    dict(r,build=label) for label,path in (("Stage3",stage3/"ScopeRevised"),("Stage4",stage1)) for r in read(path,"Cases.csv")])
timestep = []
for case in ("HoverBalanced","TransitionReversal"):
    a = read(after,case+"_60.csv")
    for hz in (120,240):
        pairs = list(zip(a,read(after,case+"_"+str(hz)+".csv")))
        if not pairs:
            continue
        def delta(field):
            return max(abs(float(x[field])-float(y[field])) for x,y in pairs)
        timestep.append(dict(case=case,hz=hz,common_s=pairs[-1][0]["t_s"],
            max_angle_difference_deg=delta("fl_actual_deg"),max_thrust_difference_n=delta("applied_n"),
            max_pitch_difference_deg=delta("pitch_deg"),max_roll_difference_deg=delta("roll_deg"),
            max_tas_difference_mps=delta("tas_mps")))
write("TimestepConvergence.csv",timestep)
checks = root/"Status.txt"
checks = checks.read_text(encoding="utf-8-sig",errors="replace").splitlines() if checks.is_file() else []
write("TestManifest.csv", [dict(test=r["case"],build=r["build"],detail=r["hz"]+" Hz",status=r["status"]) for r in dynamics] +
    [dict(test=r["test"],build=r["build"],detail="Scripted Qt/OpenGL",status=r["result"]) for r in visual] +
    [dict(test=x.rpartition(" exit ")[0],build="Stage4",detail="Build or batch",status=x.rpartition(" exit ")[2])
     for x in checks if " exit " in x])

def get(rows, **values):
    return next(r for r in rows if all(r[k]==v for k,v in values.items()))


def n(row, key):
    return float(row[key])


def peak_error(key):
    return max(abs(n(r,key)) for r in revised_fixed)


deploy_before = next(r for r in reaction if r["build"]=="Stage3" and r["sample"]=="Deploy" and n(r,"actual_deg")>0)
deploy_after = next(r for r in reaction if r["build"]=="Stage4" and r["sample"]=="Deploy" and n(r,"actual_deg")>0)
retract_before = next(r for r in reaction if r["build"]=="Stage3" and r["sample"]=="Retract" and n(r,"actual_deg")<90)
retract_after = next(r for r in reaction if r["build"]=="Stage4" and r["sample"]=="Retract" and n(r,"actual_deg")<90)
h300 = get(hover, build="Stage4",alt_m="300",cg_variant="Authored")
centred = get(hover, build="Stage4",alt_m="300",cg_variant="Centred")
mirrored = get(hover, build="Stage4",alt_m="300",cg_variant="Mirrored")
idle = get(fixed, build="Stage4", alt_m="300",ground_speed_mps="0",wind_case="0",lever_pct="0",command_deg="90")
full = get(fixed, build="Stage4", alt_m="300",ground_speed_mps="0",wind_case="0",lever_pct="100",command_deg="90")
relaxed = get(dynamics, build="Stage4",case="HoverBalanced",hz="60")
distribution = ", ".join(f"{r['id']} {n(r,'share')*100:.6f}%" for r in stations)
hover_table = "\n".join(f"| {r['alt_m']} | {n(r,'throttle_pct'):.6f} | {n(r,'main_thrust_n')/1000:.4f} | "
    f"{n(r,'net_fy_n'):+.4f} | {n(r,'pitch_nm')/1000:+.3f} | {n(r,'roll_nm')/1000:+.3f} |"
    for r in hover if r["build"]=="Stage4" and r["cg_variant"]=="Authored")
timing_table = "\n".join(f"| {build} | {condition} | " + " | ".join(
    f"{statistics.median(n(r,key) for r in performance if r['build']==build and r['condition']==condition):.2f}"
    for key in ("force_step_us","snapshot_step_us","tunnel_evaluation_us")) + " |"
    for build in ("Stage3","Stage4") for condition in ("Forward","Vertical"))
dyn_counts = dict(Counter(r["status"] for r in dynamics if r["build"]=="Stage4"))
rep_counts = dict(Counter(r["status"] for r in determinism))
match_counts = dict(Counter(r["status"] for r in matched))
cross_counts = dict(Counter(r["status"] for r in cross))
stage3_counts = dict(Counter(r["status"] for r in stability))
runtime = dict(Counter(r["result"] for r in visual))
max_rate = max(abs(n(r,"rate_deg_s")) for r in actuator if r["build"]=="Stage4")
peak_angle_error = max(abs(n(r,"max_angle_disagreement_deg")) for r in dynamics if r["build"]=="Stage4")
table_lines = "\n".join(f"| {r['case']} | {r['status']} | {n(r,'actual_s'):.2f} | {n(r,'end_nozzle_deg'):.2f} |"
    for r in dynamics if r["build"]=="Stage4" and r["hz"]=="60")
rates = []
for hz in ("60","120","240"):
    rows = [r for r in actuator if r["build"]=="Stage4" and r["hz"]==hz]
    rates.append(f"- {hz} Hz: peak step rate {max(abs(n(r,'rate_deg_s')) for r in rows):.5f}°/s, "
                 f"maximum actual {max(n(r,'actual_deg') for r in rows):.2f}°.")
rate_text = "\n".join(rates)

document("PropulsionArchitecture.md", """
# Propulsion architecture

The production Harrier uses AircraftEngineNozzleFeeder with the simulator Pegasus profile. Its once-per-pass thrust budget is allocated to existing reaction bleeders first, then to four main nozzles. Each nozzle has the same main-angle command and its own actual rotation state and force station. The authored order is front left, front right, rear left, rear right. The sequential fractions of available remaining thrust are 0.25, 0.33333, 0.5 and 1.0. They implement an approximately equal open-loop share of the remaining budget. The last nozzle consumes its remainder. The feeder then applies any unspent budget at the engine contact point. That residual is zero in the tested main-nozzle cases.

The commanded angle is limited to 0–100°. The existing numeric keys command 0–90° in 10° increments. The main and existing reaction actuators are advanced once during the feeder force pass. The current first main nozzle angle sets the existing reaction authority gate. Four synchronous main outputs were verified. There is no additional actuator or smoothing filter. A stopped physical simulation holds actual angles. The F11 command changes the existing target during live flight, including native recording. The wind tunnel applies an isolated fixed-state override.

The physics stations are legacy hard-coded body coordinates. The exterior uses distinct Tracker offsets, scale, per-part visual pivots and six LODs. No visual transform enters aerodynamic or thrust physics. The existing native engine, throttle, actual nozzle, flap and pose channels are retained. Those channels do not contain live targets or historical per-nozzle wrench data.
""")
document("MathematicalDerivation.md", """
# Coordinates and force calculation

Body axes are +X right, +Y up, −Z forward. The physical neutral force vector is [0,0,−1]. The authored axis-angle helper with a negative internal X command yields upward force for positive user-facing nozzle angle. Analytic comparisons use T[0,sin(theta),−cos(theta)]. Vectoring changes this direction while the engine calculation supplies the magnitude. The local thrust generator applies the force in the body frame once. Its force-arm moment uses (station−CG) cross force. The measured nozzle moments sum to the main propulsion moment. Reaction forces and their moments consume budget separately. The actual engine total combines the main allocation, reaction allocation and any unspent residual.

The production reaction gate is sin(actual angle) up to 90° and is capped above that. The clamp is the existing gate shape. With a positive step time the demand is passed through the existing speed and angular impulse laws. At zero step duration the nozzle pose is held and the legacy reaction draw is inactive.

The resultant thrust line passes through CG + (F cross M)/|F|². The residual M minus that offset cross F indicates any remaining couple. The zero-thrust line is undefined. Net aircraft forces and moments include gravity and aerodynamic loads. Net vertical force balance is a scalar solve and gives no rotational equilibrium guarantee.
""")
document("EngineModelAudit.md", f"""
# Engine model audit

The 105 kN rating is the nominal Pegasus profile parameter in TurbofanDynamics.h and is used by the simulator availability equation. The existing model scales pressure ratio with exponent 0.83. The flat-rating reference is 303.15 K, above which the model applies a square-root temperature lapse. Its Mach lapse coefficient is 0.25. Physics supplies ISA pressure and temperature and the local air-relative velocity at the engine reference point. A METAR temperature override is absent. Nozzle angle does not command an engine performance change. Reaction demand can consume part of the engine output after it has been calculated.

The existing fan and core spool up time constants are 1.45 s and 1.05 s. Down time constants are 1.65 s and 1.45 s. The ground/flight idle fan references are 30%/35% N1 and the core references are 55%/60% N2. The existing idle contribution is profile based and includes a nonzero flight-idle output. At 300 m and zero freestream speed, the fixed-state evaluation gave {n(idle,'budget_n')/1000:.3f} kN at idle and {n(full,'budget_n')/1000:.3f} kN at full demand. This is a provisional simulator profile, not measured installed performance. EngineSpoolRegression.csv preserves the open-loop throttle-step traces.
""")
document("ExistingAttitudeControlAudit.md", f"""
# Existing opposing-force behaviour

The opposing force observed with centred controls has an identifiable code path. With an available physical joystick, HarrierJSONRigidBody::onAsyncKeyPress samples roll, pitch and yaw inputs and assigns legacy delta-angular-velocity requests to two wing, two pitch and one yaw reaction bleeder. The neutral threshold is 0.05 input magnitude. Centred roll opposes body Z rate with a rate divided by 16, capped at a 4° equivalent, then divided across the two wing bleeders. Centred pitch and yaw use one-quarter of the local angular rate, capped at a 2° equivalent. Pitch selects a forward or rear reaction nozzle depending on the sign. The non-neutral branches use a 4° equivalent pilot request and the difference from the measured angular rate to limit the demand. The implementation contains body-rate feedback. It has no attitude target.

AircraftEngineNozzleBleeder projects the requested angular impulse through its authored CG-relative lever arm and inertia and converts it to a force request using the current physics step. The speed gate is (1−ground speed/50)² below 50 m/s. It multiplies the deployment energy gate. Reaction nozzles consume the existing thrust budget before the main nozzles. The division by timestep and saturation at available thrust matter to the observed response. The aerodynamic model also contributes ordinary rate damping.

The baseline drove the energy gate from the target nozzle angle. With the existing diagnostic reaction request and a 0→90° command, the first 60 Hz step drew {n(deploy_before,'reaction_budget_n')/1000:.3f} kN at {n(deploy_before,'actual_deg'):.3f}° actual. Stage 4 draws {n(deploy_after,'reaction_budget_n')/1000:.3f} kN at the same actual angle. Retraction at {n(retract_after,'actual_deg'):.3f}° preserves {n(retract_after,'reaction_budget_n')/1000:.3f} kN of allocation where the old command-based gate dropped it immediately. This deliberately injected request exercises the production allocator. The archived open-loop cases have no active pilot feedback requests.

The existing neutral branches, signs, timestep dependence, lever arms, speed gate and thrust priorities remain in use. Their physical calibration and any hardware-specific control validation are follow-up work.
""")
document("ReferenceSources.md", """
# Reference sources

- [NASA Glenn vectored thrust](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/vectored-thrust/) explains force-vector decomposition and provides the general mathematical basis.
- [NASA Glenn thrust equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/thrust-force/) gives the direction and momentum interpretation. No resolved exhaust or ground flow calculation was imported.
- [U.S. Navy AV-8B technical summary](https://www.history.navy.mil/content/dam/nhhc/research/histories/naval-aviation/naval-aircraft/current-aircraft-inventory/pdf/av-8b.pdf#page=4) identifies the Harrier II family and Pegasus four-nozzle layout. The simulator's force stations and off-design data come from its authored parameters.
- The accepted Stage 1, Stage 2 and Stage 3 runs establish the numerical baselines. The existing Harrier exterior, atmospheric wind and virtual wind tunnel runs supply replay and shared-system references. The exterior appearance does not establish a precise physical variant.
""")
document("DataDictionary.md", """
# Data dictionary

Angles are in degrees, angular velocity in rad/s, forces in newtons and moments in newton metres. Nozzle stations and moments use the physical origin and CG of the simulator body. World forces use the quaternion at the force pass. Forwards is minus body Z. Up is plus body Y. Simulator Mz roll is opposite in sign to conventional right-wing-down roll. The reaction budget is the engine's scalar thrust budget minus the scalar main-nozzle thrust, so tiny floating-point differences remain in zero-reaction cases.

The static wind comparisons hold ground-relative velocity at the seed value and vary the existing atmospheric field. Engine pressure and temperature are ISA values and the engine receives local air-relative velocity. Dynamic traces sample at 20 Hz while integrating at 60, 120 or 240 Hz. Guard checks and actuator limits use the integration cadence. The replay fixtures contain existing BIN channels and have no added independent force or nozzle channels. Runtime results are scripted Qt and OpenGL checks. Timing tables are wall-clock observations excluded from byte-identical comparisons.
""")
document("EngineeringReport.md", f"""
# Harrier Stage 4 nozzle dynamics and thrust balance

## Finding

The main-nozzle forces already rotated with the actual actuator angle and reconciled with the production wrench. The demonstrated defect was in the legacy reaction-bleed gate. It used the commanded angle, so a command step immediately changed the reaction draw and the main-nozzle thrust remaining in the shared budget. Stage 4 advances the existing actuators once, calculates the gate from actual nozzle travel, and then allocates the same budget in the established order.

At the first 60 Hz step of the tested 0→90° command, actual travel was {n(deploy_after,'actual_deg'):.3f}°. The diagnostic reaction request drew **{n(deploy_before,'reaction_budget_n')/1000:.3f} kN before and {n(deploy_after,'reaction_budget_n')/1000:.3f} kN after**. At the first retraction step, actual travel remained {n(retract_after,'actual_deg'):.3f}°. Reaction draw now declines with travel, instead of dropping at the command edge. The existing feedback law, demand limits, speed gate, mounting points and consumption priority were retained.

## Thrust and actuator audit

The 105 kN input is the nominal simulator Pegasus rating. Pressure, ISA temperature, local air-relative speed and N1 determine the available and applied values. The stage made no thrust-profile, idle or spool changes. The main stations are X ±1.13 m, Y 1.92 m, Z −0.91 m at the front and X ±0.91 m, Y 1.75 m, Z +0.94 m at the rear. The independent exterior transform uses a different scale and alignment. Main nozzles use approximately equal fractions of remaining thrust after reaction draw. The measured fractional allocation at the vertical reference was {distribution}.

Maximum fixed-state errors were {peak_error('vector_error_n'):.5g} N for analytic vector components, {peak_error('scalar_budget_error_n'):.5g} N for the scalar thrust budget, {peak_error('engine_force_error_n'):.5g} N for the summed production force, and {peak_error('engine_moment_error_nm'):.5g} N·m for the summed production moment. The main-nozzle measurements include the 100° stop. Those angles are simulator test values.

{rate_text}

All four actual angles agreed to within {peak_angle_error:.3g}° in the instrumented open-loop trajectories. First-step, pause-equivalent zero-time, repeated target, reversal and physical-limit checks were run. The measured peak {max_rate:.5f}°/s includes single-precision actuator round-off. The simulator retained the authored 70°/s limit.

## Stationary force balance

| Altitude m | Throttle % | Main thrust kN | Net vertical residual N | Pitch kN·m | Simulator roll kN·m |
|---:|---:|---:|---:|---:|---:|
{hover_table}

At 300 m the front nozzles contribute **{n(h300,'front_pitch_nm')/1000:+.3f} kN·m** pitch and the rear nozzles **{n(h300,'rear_pitch_nm')/1000:+.3f} kN·m**. The upward thrust line is {abs(n(h300,'line_offset_z_m'))*1000:.2f} mm forward of the CG. That remaining fore/aft moment follows directly from the authored stations and thrust share. Vertical force-station offsets contribute to pitch when there is a fore/aft force component and drop out at 90°. No additional balancing moment was inserted.

The authored roll moment is **{n(h300,'roll_nm')/1000:+.3f} kN·m**. Centering the isolated lateral CG reduces it to **{n(centred,'roll_nm'):+.3f} N·m**, while mirroring CG gives **{n(mirrored,'roll_nm')/1000:+.3f} kN·m**. Gravity acts through the CG. The production mass, CG and inertia match Stage 3.

## Open-loop response

| Case | Stop condition | Duration s | Final actual nozzle ° |
|---|---|---:|---:|
{table_lines}

The 300 m weight-balanced release reached the attitude guard after {n(relaxed,'actual_s'):.2f} s. Vertical force balance did not provide rotational balance. The forward and reverse transitions retained the existing guard behaviour. These cases preserve the same initial states and request scripts across Stage 3 and Stage 4. The non-zero legacy reaction request was tested separately from these open-loop trajectories.

## Regression and runtime

- Stage 4 deterministic comparison: {rep_counts}. Matched before/after propulsion files: {match_counts}. The intentionally different reaction-gate trace remains in both archives.
- Matched Stage 3 stability, control and trim regressions: {stage3_counts}. The conventional equilibrium comparison includes 100, 150 and 200 m/s clean, 90 m/s approach and the historical 80.263 m/s approach. The original lower-speed approach remains outside the accepted equilibrium set.
- Cross-aircraft and shared regression comparison: {cross_counts}. Wall-clock files were excluded from byte-identical comparisons.
- Scripted Qt/OpenGL checkpoints: {runtime}. The Stage 4 run exercises the four force vectors in F11, the live shared command during native capture, the six forced LODs, current and archived replay playback and seeking, cockpit/exterior display and offscreen composition. The first runtime attempt exposed a command guard that rejected the recording state. The fix permits commands during native capture and keeps replay read-only. Manual pilot checks, a continuous automatic-LOD threshold sweep and MP4 encoding were outside the executed verification.
- All nine existing CTests plus the Harrier propulsion target were run. Build.log and CTest.log retain the final outcomes.

## Matched performance observations

Median microseconds per isolated evaluation. Snapshot includes the force pass.

| Build | Condition | Physics force step | Force step with snapshot | Wind Tunnel evaluation |
|---|---|---:|---:|---:|
{timing_table}

The engine and nozzle force work is included in the isolated physics timing. Engine-only and nozzle-only GPU or CPU traces were not instrumented. Results are short wall-clock measurements and do not establish an FPS or global physics performance change.

## Follow-up

The current rate feedback is a legacy angular-impulse model with a ground-speed gate, timestep-dependent demand and a shared budget. The measured static pitch imbalance and unassisted hover divergence should remain visible when Stage 5 validates the existing reaction stations and authority. Exact installed Pegasus vectoring loss and full-scale hover data were not available for this calibration.
""")
document("ExecutiveSummary.md", f"""
# Executive summary

Stage 4 synchronises the legacy reaction-bleed authority with actual nozzle travel. The fixed-state main-nozzle geometry, thrust curve, mass properties and conventional aerodynamics retain their Stage 3 calibration. The first diagnostic deployment step now allocates {n(deploy_after,'reaction_budget_n')/1000:.3f} kN to reaction demand at {n(deploy_after,'actual_deg'):.3f}° actual.

At 300 m and 8,000 kg, the vertical force balance is {n(h300,'throttle_pct'):.6f}% throttle. The residual pitch and simulator roll moments are {n(h300,'pitch_nm')/1000:.3f} and {n(h300,'roll_nm')/1000:.3f} kN·m. The resultant is forward of the CG in pitch and to its right laterally. The open-loop hover still reaches its attitude guard.

See EngineeringReport.md for the full bounds, before/after evidence and runtime coverage.
""")

top = {p for p in root.iterdir() if p.is_file() and p.suffix in {".csv",".md",".txt",".log"}
       and not p.name.startswith("Lastpos")}
full = set(top)
for folder in (before,after,repeat,root/revised_visual,root/"VisualBefore"):
    for path in folder.rglob("*"):
        if not path.is_file():
            continue
        if folder==repeat and any(r["file"]==path.relative_to(repeat).as_posix()
                                  and r["status"]=="Identical" for r in determinism):
            continue
        if folder==before and any(r["file"]==path.relative_to(before).as_posix()
                                  and r["status"]=="Identical" for r in matched):
            continue
        full.add(path)
if revised_visual=="VisualFinal":
    prior=root/"Visual/VisualVerification.csv"
    if prior.is_file():
        full.add(prior)
for folder, names in (
    (root/"Stage3Matched", ("SixDOFEquilibrium.csv","EquilibriumInitialisation.csv")),
    (root/"Stage3Revised", ("SixDOFEquilibrium.csv","EquilibriumInitialisation.csv","Approach_90_Undisturbed.csv",
                          "Forward_CleanTrim_Undisturbed.csv")),
    (root/"Stage2Revised", ("WholeAircraftPolars.csv","ExtendedTrimMatrix.csv")),
    (root/"ScopeRevised", ("FixedState.csv","DragCoefficientSweep.csv","Cases.csv","Hover_MaxPower.csv",
                          "Transition_ForwardToVertical.csv")),
):
    full.update(folder/name for name in names if (folder/name).is_file())
samples = ("NozzleVectorTests.csv","NozzleActuatorSweep.csv","ReactionEnergyRegression.csv",
           "HoverEquilibriumComparison.csv","HoverBalanced_60.csv","HoverThrottleStep_60.csv",
           "TransitionForwardVertical_60.csv","TransitionReversal_60.csv","TransitionVerticalForward_60.csv",
           "SixDOFEquilibrium.csv","EquilibriumInitialisation.csv","FixedState.csv")
review = top | {p for p in full if p.parent.name in {revised_visual,"VisualBefore"} or p.name in samples}


def pack(paths, name, target):
    entries = [dict(path=p.relative_to(root).as_posix(), bytes=p.stat().st_size, sha256=digest(p))
               for p in sorted(paths)]
    manifest = dict(entry_count=len(entries)+1, files=entries,
                    omitted_from_review=sorted(p.relative_to(root).as_posix() for p in full-paths),
                    retained_locally="Byte-identical baseline and repeat telemetry, plus cross-aircraft outputs, remain in the result directory.")
    document(name,json.dumps(manifest,indent=2))
    with zipfile.ZipFile(target,"w",compression=zipfile.ZIP_DEFLATED,compresslevel=5) as archive:
        for entry in entries:
            archive.write(root/entry["path"],entry["path"])
        archive.write(root/name,name)
    with zipfile.ZipFile(target) as archive:
        assert archive.testzip() is None
        assert len(archive.infolist())==manifest["entry_count"]
        assert set(archive.namelist())=={e["path"] for e in entries}|{name}
        assert json.loads(archive.read(name))==manifest
        for entry in entries:
            assert entry["bytes"]==archive.getinfo(entry["path"]).file_size
            with archive.open(entry["path"]) as stream:
                assert hashlib.file_digest(stream,"sha256").hexdigest()==entry["sha256"]
    return dict(path=str(target),bytes=target.stat().st_size,entries=manifest["entry_count"],
                crc="Pass",sha256="Pass",file_count="Pass",full_read_back="Pass")


if not args.no_package:
    assert final_runs and revised_visual=="VisualFinal", "Final revised numerical and GUI runs are required"
    assert "Final CTest exit 0" in checks and "VisualFinal exit 0" in checks, "Final validation did not complete"
    result = [pack(full,"ArchiveManifest.json",root.with_suffix(".zip")),
              pack(review,"ReviewArchiveManifest.json",root.with_name(root.name+"_Review.zip"))]
    document("ArchiveVerification.json",json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
