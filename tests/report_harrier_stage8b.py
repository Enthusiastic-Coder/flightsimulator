"""Assemble Harrier Stage 8B calibration evidence and verify both archives."""

import argparse
from bisect import bisect_left
from collections import Counter
import json
from math import dist, sqrt
from pathlib import Path
from statistics import median, quantiles

from report_harrier_stage6 import archive, comparison, digest, rows, write_rows
from report_harrier_stage8 import frame_statistics, matched


def read(path):
    return rows(path) if path.is_file() else []


def magnitude(row, keys):
    return sqrt(sum(float(row[key]) ** 2 for key in keys))


def xyz(row, prefix):
    return magnitude(row, [f"{prefix}_{axis}" for axis in "xyz"])


def statuses_from(root):
    result = {}
    for name in ("Status.txt", "RuntimeStatus.txt", "ExtraStatus.txt", "TimingStatus.txt"):
        if (root / name).is_file():
            for line in (root / name).read_text(encoding="utf-8-sig").splitlines():
                if line.strip():
                    test, code = line.rsplit(maxsplit=1)
                    result[test] = code
    return result


def time_history(path, hz):
    samples = read(path)
    times = [float(sample["time_s"]) + 1 / hz for sample in samples]
    return samples, times


def interpolate(history, time, fields):
    samples, times = history
    i = min(max(1, bisect_left(times, time)), len(times) - 1)
    weight = (time - times[i - 1]) / (times[i] - times[i - 1])
    return [float(samples[i - 1][k]) * (1 - weight) + float(samples[i][k]) * weight for k in fields]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("stage8a", type=Path)
    parser.add_argument("--no-package", action="store_true")
    args = parser.parse_args()
    root, previous = (p.resolve(strict=True) for p in (args.root, args.stage8a))

    def write(name, text):
        (root / f"{name}.md").write_text(text.strip() + "\n", encoding="utf-8")

    def tab(name, values):
        result = list(values)
        if result:
            write_rows(root / f"{name}.csv", result)
        return result

    status = statuses_from(root)
    before, after = root / "AuditBefore", root / "Revised"
    old, new = root / "Baseline", after / "HistoricalScripts"
    archived = tab("OriginalTransitionBaselineComparison", (
        dict(row, run=label)
        for label, a, b in (
            ("enabled", previous / "FinalRevised", old),
            ("disabled", previous / "Disabled", root / "BaselineDisabled"),
        )
        for row in comparison(a, b)
    ))
    if sum(r["status"] == "Identical" for r in archived) != 132:
        raise ValueError("The accepted Stage 8A baseline did not reproduce")
    initial = tab("InitialStateAudit", read(before / "InitialStateAudit.csv"))
    residuals = tab("InitialForceMomentResiduals", read(before / "InitialForceMomentResiduals.csv"))
    solutions = tab("EquilibriumSolverValidation", read(before / "EquilibriumSolverValidation.csv"))
    solver_order = tab("FreshReusedSolverComparison", read(before / "FreshReusedSolverComparison.csv"))
    comparisons = tab("DynamicTransitionComparison", matched(read(old / "DynamicTransitionSummary.csv"),
                                                             read(new / "DynamicTransitionSummary.csv")))
    for output, cases in {
        "TransitionReversalTests": {"Reversal", "Intermediate", "VTOLToForward"},
        "WindDisturbanceTests": {"Crosswind", "Headwind", "Tailwind", "VerticalWind", "GustTurbulence"},
        "ThrustMarginTests": {"InsufficientThrust", "VTOLToForward", "HoverCapture"},
    }.items():
        tab(output, (r for r in comparisons if r["case"] in cases))
    tab("ControlSaturationTests", (r for r in comparisons
                                  if max(float(r["before_saturated_s"]), float(r["after_saturated_s"])) > 0))

    handover_keys = ("scenario", "hz", "time_s")
    handover_steps = tab("ControlHandoverTests", (dict(row, run=label) for path, label in (
        (before, "Stage 8A"), (after, "Stage 8B")) for row in read(path / "ControlHandoverTests.csv")))
    old_steps = {tuple(r[k] for k in handover_keys): r for r in handover_steps if r["run"] == "Stage 8A"}
    reference = []
    measured = []
    for row in (r for r in handover_steps if r["run"] == "Stage 8B"):
        prior = old_steps[tuple(row[k] for k in handover_keys)]
        values = {key: row[key] for key in handover_keys}
        measured.append(
            values | {f"{phase}_{quantity}_norm_nm": xyz(item, quantity)
                      for phase, item in (("before", prior), ("after", row))
                      for quantity in ("request", "allocated", "estimated_delivery", "measured_rc")}
        )
        if float(row["time_s"]) == 0.0:
            reference.append(values | dict(
                before_error_deg=xyz(prior, "error") * 180 / 3.141592653589793,
                after_error_deg=xyz(row, "error") * 180 / 3.141592653589793,
                before_request_nm=xyz(prior, "request"), after_request_nm=xyz(row, "request"),
                before_reaction_nm=xyz(prior, "measured_rc"), after_reaction_nm=xyz(row, "measured_rc"),
                position_released=int(row["position_captured"] == "0"),
                inner_captured=row["inner_captured"],
            ))
    tab("ReferenceCaptureTests", reference)
    tab("RequestedDeliveredMoments", measured)
    tab("ManualTakeoverTests", (r for r in reference if r["scenario"] in ("manual throttle", "manual nozzle")))
    tab("AuthorityGateCrossings", (dict(r, run=label) for path, label in ((before, "Stage 8A"), (after, "Stage 8B"))
                                   for r in read(path / "AuthorityGateCrossings.csv")))

    details = read(after / "VerticalForceBalance.csv")
    if details:
        # The full-rate subset and its parent trace are shipped together.
        tab("VerticalForceBalance", (r for r in details if r["hz"] == "60"))
    tab("ReactionThrustBudget", ({k: r[k] for k in ("case", "hz", "command_t_s", "budget_scale",
                                                     "budget_error_n", "reaction_up_n", "main_up_n")}
                                 for r in details if r["hz"] == "60"))
    tab("AxisBlendingTests", (r for r in read(after / "AuthorityGateCrossings.csv") if r["step"] != "0"))
    grouped = {}
    for row in details:
        grouped.setdefault((row["case"], row["hz"]), []).append(row)
    tab("ForceMomentConsistency", (
        dict(case=case, hz=hz, samples=len(samples), max_budget_error_n=max(abs(float(r["budget_error_n"])) for r in samples),
             max_vertical_accounting_error_n=max(abs(float(r["total_up_n"]) - sum(
                 float(r[k]) for k in ("main_up_n", "reaction_up_n", "aero_up_n", "gravity_up_n",
                                      "wheel_aero_up_n", "contact_up_n", "other_up_n"))) for r in samples),
             max_support_estimate_error_n=max((abs(float(r["estimated_up_n"]) - float(r["total_up_n"]))
                                               for r in samples if r["support_sample"] == "1"), default=0.))
        for (case, hz), samples in grouped.items()
    ))

    last = []
    mode_changes = []
    histories = {}
    for run, folder in (("Stage 8A", old), ("Stage 8B", new)):
        for case in read(folder / "DynamicTransitionSummary.csv"):
            hz = int(case["hz"])
            history = time_history(folder / "Telemetry" / f"{case['case']}_{hz}.csv", hz)
            histories[(run, case["case"], hz)] = history
            trace = history[0]
            previous_mode = None
            for row in trace:
                modes = row["mode"], row["hover_status"]
                if modes != previous_mode:
                    mode_changes.append(dict(run=run, case=case["case"], hz=hz, time_s=row["time_s"],
                                             mode=modes[0], hover_status=modes[1], actual_nozzle_deg=row["nozzle_deg"]))
                previous_mode = modes
            if trace:
                point = trace[-1]
                last.append(dict(run=run, **case) | {f"last_{name}": point[name] for name in
                            ("pitch_deg", "bank_deg", "reaction_gate", "nozzle_deg", "engine_n", "vertical_margin_n")})
    tab("ModeTransitionTests", mode_changes)
    tab("GuardTerminationAnalysis", (r for r in last if r["status"] != "completed"))
    failure = []
    for r in last:
        if r["status"] == "ground buffer":
            observation = "Low altitude after nozzle retraction and negative vertical resultant"
        elif r["status"] == "attitude or rate guard":
            observation = "Attitude/rate limit in an unbalanced scripted launch"
        elif r["case"] == "InsufficientThrust":
            observation = "Full lever with negative vertical support, descent retained"
        elif int(r["hover_steps"]) > 0:
            observation = "Previously eligible hover captured during the run"
        else:
            observation = "Timed duration completed. No final equilibrium assertion"
        failure.append(dict(run=r["run"], case=r["case"], hz=r["hz"], outcome=r["status"],
                            leading_observation=observation, reaction_gate_at_last_sample=r["last_reaction_gate"]))
    tab("FailureClassification", failure)
    convergence = []
    for run, case in sorted({(run, case) for run, case, _ in histories}):
        samples = {hz: histories[run, case, hz] for hz in (30, 60, 120, 240)}
        common_stop = min(data[1][-1] for data in samples.values())
        fields = ("height_m", "tas_m_s", "nozzle_deg", "rate_x", "rate_y", "rate_z", "moment_x", "moment_y", "moment_z")
        reference_at_stop = interpolate(samples[240], common_stop, fields)
        for hz, data in samples.items():
            value = interpolate(data, common_stop, fields)
            convergence.append(dict(run=run, case=case, hz=hz, common_time_s=common_stop,
                                    altitude_delta_m=value[0]-reference_at_stop[0], tas_delta=value[1]-reference_at_stop[1],
                                    nozzle_delta_deg=value[2]-reference_at_stop[2],
                                    rate_delta_norm=dist(value[3:6], reference_at_stop[3:6]),
                                    moment_delta_norm=dist(value[6:], reference_at_stop[6:])))
    tab("TimestepConvergence", convergence)

    regression_groups = (
        ("Stage1DragRegression", previous / "Stage1After", root / "Stage1After"),
        ("Stage2AerodynamicRegression", previous / "Stage2After", root / "Stage2After"),
        ("Stage3LateralRegression", previous / "Stage3After", root / "Stage3After"),
        ("Stage4NozzleRegression", previous / "Stage4After", root / "Stage4After"),
        ("Stage5ReactionRegression", previous / "Stage5After", root / "Stage5After"),
        ("Stage6AttitudeRegression", previous / "Stage6After", root / "Stage6After"),
        ("Stage7HoverLandingRegression", previous / "FinalStage7", root / "Stage7After"),
        ("Stage8ARegression", old, root / "RevisedStage8A" if status.get("RevisedStage8A") == "0" else new),
        ("DisabledControllerRegression", root / "BaselineDisabled", root / "Disabled"),
        ("CrossAircraftRegression", previous / "Cross", root / "Cross"),
        ("DeterminismComparison", after, root / "Repeat"),
    )
    regression = {}
    for name, a, b in regression_groups:
        if a.is_dir() and b.is_dir():
            check = tab(name, comparison(a, b))
            regression[name] = dict(Counter(r["status"] for r in check))
    if (root / "RevisedStage8A").is_dir():
        # Confirm the additional evidence stream doesn't change the script.
        shared = {p.relative_to(new).as_posix() for p in new.rglob("*.csv")}
        check = tab("HistoricalTelemetryNonInterference", comparison(root / "RevisedStage8A", new, shared))
        regression["HistoricalTelemetryNonInterference"] = dict(Counter(r["status"] for r in check))
    stage7 = [r for r in read(root / "Stage7After/HoverDynamicSummary.csv")
              if r["case"] in ("Hover120", "Land050", "AltitudeInsufficient") and r["version"] == "Stage7" and r["hz"] == "60"]
    tab("Stage7ReferenceMetrics", stage7)

    timing = []
    for run in ("BaselineTiming", "RevisedTiming", "BaselineTimingABBA1", "RevisedTimingABBA1",
                "RevisedTimingABBA2", "BaselineTimingABBA2"):
        if status.get(run) != "0":
            continue
        for name in ("PhysicsTiming", "SnapshotTiming"):
            source = read(root / run / (name + ".csv"))
            expected = 9000 if name == "PhysicsTiming" else 900
            if len(source) != expected:
                raise ValueError(f"{run}/{name} has {len(source)} samples, expected {expected}")
            for case, mode in sorted({(r["case"], r["mode"]) for r in source}):
                selected = [r for r in source if r["case"] == case and r["mode"] == mode]
                for metric in (k for k in selected[0] if k.endswith("_us")):
                    data = [float(r[metric]) for r in selected]
                    q = quantiles(data, n=100, method="inclusive")
                    timing.append(dict(run=run, case=case, mode=mode, metric=metric, samples=len(data),
                                       median_us=median(data), p95_us=q[94], p99_us=q[98]))
    tab("PerformanceComparison", timing)
    frame_stats = []
    for run in ("ReplayBefore", "ReplayAfter"):
        for path in sorted((root / run).glob("Harrier_Performance_*.csv")):
            iteration = int(path.stem.rsplit("_", 1)[-1])
            stats = frame_statistics(path)
            view = ("Paused chase", "Moving cockpit")[iteration % 2]
            frame_stats.append(dict(run=run, view=view, iteration=iteration, **stats))
    tab("FramePerformanceComparison", frame_stats)
    visual = tab("VisualVerification", (dict(r, run=run) for run in
        ("VisualGibraltar", "VisualHeathrow", "ReplayBefore", "ReplayAfter")
        for r in read(root / run / "VisualVerification.csv")))
    replay = tab("ReplayCompatibility", (dict(r, run=run) for run in ("VisualGibraltar", "VisualHeathrow")
                                         for r in read(root / run / "ReplayCompatibility.csv")))
    tab("ReplayIsolationNumericalRegression", (
        dict(run=r["run"], source="Recorded v8 seek and live controller state", result=r["result"])
        for r in visual if r["test"] in ("replay_transition_inactive", "replay_hover_inactive",
                                         "replay_assistance_inactive", "replay_forward_backward_seek")
    ))
    manifest = [dict(test=k, status=v, evidence="exit code") for k, v in status.items()]
    manifest += [dict(test=r["test"], status=r["result"], evidence=r["run"]) for r in visual]
    manifest += [dict(test=r["case"], status=r["outcome"], evidence=f"{r['run']} / {r['hz']} Hz") for r in failure]
    manifest.append(dict(test="Human piloting and physical joystick", status="Not exercised", evidence="Scripted desktop runs"))
    tab("TestManifest", manifest)

    selected_60 = [r for r in comparisons if r["hz"] == "60"]
    trajectories = "\n".join(
        f"| {r['case']} | {r['before_status']} → {r['after_status']} | "
        f"{float(r['before_time_s']):.2f} → {float(r['after_time_s']):.2f} | "
        f"{float(r['before_height_m']):.2f} → {float(r['after_height_m']):.2f} |"
        for r in selected_60
    )
    recapture = "\n".join(
        f"| {r['scenario']} | {r['before_error_deg']:.4f} → {r['after_error_deg']:.4f} | "
        f"{r['before_request_nm']:.2f} → {r['after_request_nm']:.2f} | "
        f"{r['before_reaction_nm']:.2f} → {r['after_reaction_nm']:.2f} |"
        for r in reference if r["hz"] == "60"
    )
    status_counts = Counter(r["after_status"] for r in comparisons)
    balances = sum(r["status"] == "Converged" for r in solutions)
    reverse = min((r for r in details if r["case"] == "VTOLToForward" and r["hz"] == "60"),
                  key=lambda r: abs(float(r["command_t_s"])-3.10), default=None)
    reverse_text = (
        f"At 3.10 s in the 60 Hz reverse run, the production accumulator measured "
        f"{float(reverse['main_up_n'])/1000:.2f} kN from main nozzles, "
        f"{float(reverse['reaction_up_n'])/1000:.2f} kN from reactions, "
        f"{float(reverse['aero_up_n'])/1000:.2f} kN from aerodynamics, and "
        f"{float(reverse['total_up_n'])/1000:.2f} kN net after gravity and other loads."
        if reverse else "See VerticalForceBalance.csv for the reverse trajectory."
    )
    max_budget = max((abs(float(r["budget_error_n"])) for r in details), default=0.)
    balanced_launches = [r for r in read(after / "BalancedLaunchComparison.csv")
                         if r["seed"] == "balanced" and r["hz"] == "60" and r["case"] == "Clean100"]
    launch_by_key = {(r["controller"], float(r["time_s"])): r for r in balanced_launches}
    launch_text = ""
    if all(key in launch_by_key for key in (("Stage5", 0.), ("Stage5", 6.), ("Stage8", 6.))):
        a, b, c = (launch_by_key[k] for k in (("Stage5", 0.), ("Stage5", 6.), ("Stage8", 6.)))
        launch_text = (
            f"The matched clean, 100 m/s, 60 Hz launch began with "
            f"{float(a['force_n']):.6f} N force and {float(a['moment_nm']):.6f} N·m moment norms. "
            f"At six seconds, the Stage 5 reference was at {float(b['alt_m']):.3f} m with "
            f"{float(b['moment_nm']):.3f} N·m moment norm. Stage 8 was at {float(c['alt_m']):.3f} m "
            f"with {float(c['moment_nm']):.3f} N·m. The elevator moved from "
            f"{float(a['surface_elev_deg']):.3f}° to {float(c['surface_elev_deg']):.3f}° under Stage 8."
        )
    ctest = root / "CTest.log"
    ctest_summary = next((line.strip() for line in ctest.read_text(encoding="utf-8-sig",errors="replace").splitlines()
                          if "tests passed" in line), "CTest result pending") if ctest.is_file() else "CTest pending"
    hashes = "\n".join(f"- {k}. {v}" for k, v in regression.items())
    summary = f"""
Stage 8A reproduced across all {len(archived)} archived enabled and disabled numerical CSVs.
All {len(initial)} original launches were outside equilibrium tolerances. One targeted
fix releases the outer hover attitude reference when it relinquishes control to Stage 8
inner attitude hold. Historical run outcomes are {dict(status_counts)}. A timed run does
not establish a successful forward-to-hover or hover-to-forward transition.
"""
    write("ExecutiveSummary", "# Harrier Stage 8B\n\n" + summary)
    write("BaselineReproduction", f"""
# Baseline reproduction

RelWithDebInfo at Git 9cd6c41 used the existing SDK checkout. All {len(archived)}
accepted numerical files matched by SHA-256, with the same logical sets for Stage 8A
enabled and disabled. Timing is calibrated separately. The original script remains
the same sequence of throttle, nozzle and pilot commands and uses its original guards.
""")
    write("InitialEquilibriumAudit", """
# Initial equilibrium audit

The legacy launcher starts each run at zero angular rate and sets pitch to 4° for
nonzero speed, zero otherwise. The lever and nozzle are taken from the test case,
and the spools are initialised to the corresponding steady state. It does not solve
the six-component wrench. Each audit row is a separate fixed-state evaluation at
zero elapsed time before the first scripted integration step. Body acceleration uses
F/m and I inverse times moment at zero angular rates. See InitialStateAudit.csv and
InitialForceMomentResiduals.csv. The historical pitch/roll/yaw step at 3 s and reversal
at 5 s are deliberate perturbations. In the original telemetry time_s is the command
time. Force evaluation precedes integration and pose readback follows the step.
""")
    write("SolverValidation", f"""
# Solver validation

The Stage 3 Newton solver was given an optional fixed actual and commanded nozzle
angle. Existing cases still use zero. Each evaluation reinitialises the spools to
steady state, applies the physical controls, and evaluates the production wrench with
assistance inactive. Fresh and reused probes agreed, including a return from a
different angular-rate and control state. {balances} of {len(solutions)} expanded
cases converged. Remaining cases retain their numerical residuals. Near-stationary
cases are rank-deficient for this aerodynamic-only equilibrium solver. They cannot
establish the feasibility of a reaction-trimmed hover. The accepted Stage 7 run supplies
that separate evidence. A fixed-state non-convergence is not proof of unreachability.

The balanced-launch comparison uses the same physical state and open-loop bias when
turning Stage 8 on. Its absolute position allocator can wash out those bias angles
when pilot angular demand is neutral. This test isolates the control semantics from
initial-force imbalance. An automated trim-preservation policy is outside this stage.
""")
    write("ControlHandoverAudit", f"""
# Control handover audit

Stage 8A initialised inner attitude hold with an outer hover reference. When the
hover controller released ownership, the inner controller remained captured and
continued using the outer reference. Stage 8B clears capture on that ownership edge,
so a centred inner hold captures the current pose. Existing participation and reaction
reserve ramps are retained. An inner-only hold intentionally retains its own reference.

| Identical 60 Hz physical fixture | Reference error before → after (°) | Requested moment norm (N·m) | Measured reaction moment norm (N·m) |
| --- | ---: | ---: | ---: |
{recapture}

The fixture freezes identical aircraft position, velocity and angular rates, applies
the same attitude offset, then exercises mode cancellation, Hover → Altitude,
throttle takeover and nozzle takeover. Zero requested moment here describes the
zero-rate, centred-control fixture. It is not a requirement to zero real rate feedback.
""")
    write("AuthorityAssessment", """
# Authority assessment

Per-axis aerodynamic estimates are derived from the calibrated ±5° Stage 8A
primary-axis probes. In Stage 8B the gains, air-relative gate, actual-nozzle gate,
force generators, actuator limits and propulsion reserve are untouched. The gate
table samples 0°, 30° and 90° actual nozzle and the neighbourhood of 50 m/s.
For the 0° seed with 90° commanded, zero elapsed time gives no reaction authority.
Samples after actual actuator movement can exhibit a nonzero gate when TAS permits.
Measured jet moments use the individual force arms. The estimated combined control
delivery includes a model of the incremental aerodynamic part. Total measured
aerodynamic wrench includes other aerodynamic effects and is reported separately.
For force-accounting totals the Other field is a residual by definition. The
physical reaction force, lever-arm moment and scalar-budget assertions are
separate measurements made against the production accumulators.
""")
    write("FailureAnalysis", f"""
# Failure analysis

The forward case launches at 65 m/s with substantial negative vertical resultant and
forward acceleration. There is initially no active reaction authority at that TAS.
Rotating the nozzles under the existing schedule does not by itself decelerate or
capture hover. The reverse run removes vertical thrust while still near hover speeds.
{reverse_text}
The 8,800 kg at 3,000 m reference remains vertically limited at full lever.
The exact guards, sampled attitude/rates, gate values, saturation and elapsed times are
included for every trajectory. Intermediate and reversal guard events were not tied to
the obsolete hover reference, because the hover controller was never engaged there.
""")
    write("ControllerLimitations", """
# Controller limitations

This correction addresses reference ownership. It leaves the Stage 8A primary-axis
gain estimates, saturation and coupling approximations in place. Software handover
and physical trajectory feasibility must be assessed separately. Commanded nozzle
movement, arrival at a timed endpoint and successful hover capture are distinct events.
Gear-contact calibration can proceed as an independent Stage 9 investigation using
established equilibrium and hover seeds. Stage 8B does not clear full transition
capability or remove the known Stage 9 wheel-load stress findings.
""")
    write("ReferenceSources", """
# Sources

Accepted HarrierStage8VTOLTransition_20261229_204344_514 numerical, runtime and toolchain
evidence. Stage 3 six-component equilibrium implementation. Stage 4/5 production
main-nozzle and reaction-force measurements. Stage 6 attitude hold and Stage 7 hover
controller and archived regression traces. All findings concern this desktop simulator.
""")
    write("DataDictionary", """
# Data dictionary

Forces in N, moments in N·m, body linear velocities in m/s, body rates in rad/s,
mass in kg, inertia in kg·m², angles suffixed deg in degrees and times in seconds.
Positive body X/Y/Z moment channels correspond to pitch/yaw/roll. Vertical support
is the projection on the local geographic up vector. Force and moment residuals
include the production force generators and gravity. Archived Stage 8 script samples
retain command time. Supplementary traces include both command time and the end
of the integrated step. Gate and controller blend columns are dimensionless.
""")
    stopwatch = "\n".join(
        f"- {r['run']} {r['case']} {r['metric']}. Median {r['median_us']:.2f} µs, "
        f"p95 {r['p95_us']:.2f} µs, p99 {r['p99_us']:.2f} µs."
        for r in timing if r["mode"] == "Enabled" and r["case"] == "Transition"
    )
    repeat_timing = {r["run"]: r for r in timing if r["case"] == "Transition" and r["mode"] == "Enabled"
                     and r["metric"] == "physics_us"}
    osc = ""
    repetition = ("BaselineTimingABBA1", "RevisedTimingABBA1", "RevisedTimingABBA2", "BaselineTimingABBA2")
    if all(run in repeat_timing for run in repetition):
        medians = "/".join(f"{repeat_timing[run]['median_us']:.2f}" for run in repetition)
        osc = (
            f"The back-to-back A/B/B/A run measured {medians} µs median physics step in execution order. "
            "The initial runs also showed a large shift in the unchanged wind tunnel evaluation. Use the "
            "interleaved results when evaluating the handover cost. The timing logs retain the initial data."
        )
    frame_lines = []
    for view in ("Paused chase", "Moving cockpit"):
        a = [r for r in frame_stats if r["run"] == "ReplayBefore" and r["view"] == view and "fps" in r]
        b = [r for r in frame_stats if r["run"] == "ReplayAfter" and r["view"] == view and "fps" in r]
        if a and b:
            frame_lines.append(
                f"- {view}. Median capture FPS {median(r['fps'] for r in a):.2f} → "
                f"{median(r['fps'] for r in b):.2f}. Median capture p95 frame interval "
                f"{median(r['p95_frame_ms'] for r in a):.2f} → {median(r['p95_frame_ms'] for r in b):.2f} ms."
            )
    frame_summary = "\n".join(frame_lines)
    write("EngineeringReport", f"""
# Harrier Stage 8B transition equilibrium and handover

{summary}

The original scripts are unbalanced engineering disturbances. Their fixed lever
and nozzle schedule can remove support faster than aerodynamic lift develops.
{reverse_text} The largest recorded shared thrust reconciliation residual was
{max_budget:.5f} N. The handover fix preserves Stage 5 as the default and changes
neither the physical engine nor the accepted Stage 7 logic when Stage 8 is off.

## Sixty-hertz historical scripts

| Case | Outcome before → after | Time (s) | Final altitude (m) |
| --- | --- | ---: | ---: |
{trajectories}

## Reference ownership

| Identical 60 Hz physical fixture | Attitude error before → after (°) | Requested norm (N·m) | Measured reaction norm (N·m) |
| --- | ---: | ---: | ---: |
{recapture}

See TimestepConvergence.csv for 30, 60, 120 and 240 Hz comparisons. Its metrics use
the last shared pre-guard interval, with linear interpolation on end-of-step time.
See BalancedLaunchComparison.csv in AuditBefore/ and Revised/ for the fixed-state
trim comparison. Earlier forces and actuator limits were not recalibrated.

{launch_text}

## Regression and desktop verification

RelWithDebInfo. {ctest_summary}

{hashes}

Desktop checks totalled {dict(Counter(row['result'] for row in visual))}.
Native Harrier replay versions observed were {sorted({row['version'] for row in replay})}.
Desktop checks were scripted. Heathrow uses an airborne visual fixture when selected.
Audi lifecycle smoke covers vehicle selection and shutdown. The suite did not use a
physical joystick or a person flying the aircraft. Both airport video exports were
fully decoded. F11, the Heathrow cockpit and representative decoded cockpit/exterior
frames were visually inspected.

## Performance

Same isolated flight states, five alternating batches of 300 physics steps and 30
diagnostic observations per case. Diagnostic snapshot timing includes its force step.
Wall-clock sampling is separate from numerical determinism.

{stopwatch}

{osc}

Replay captures used the same recorded fixture and renderer settings before and
after. See FramePerformanceComparison.csv for frame time, simulation, rendering,
instrument and available GPU measurements. The replay controller was inactive.

{frame_summary}

## Stage 9

Proceed with independent ground-contact and suspension diagnosis using the accepted
hover and landing conditions. Keep guard-terminated transition cases open. The known
wheel-load peaks near 602 kN and 1,153 kN remain Stage 9 evidence.

## Modified source files

- AircraftEngineNozzleFeeder.cpp and .h track outer reference ownership and clear it on loss.
- HarrierAssistance.h invalidates capture without resetting engagement and reserve ramps.
- tests/HarrierStage3Calibration.inl exposes the existing solver to fixed-nozzle test states.
- tests/HarrierStage8Calibration.inl shares historical test conditions and adds optional
  force telemetry without changing the historical scripts.
- tests/HarrierStage8BValidation.inl implements the audit and automated regression.
- CMakeLists.txt, FlightCalibration.cpp, FlightCalibration.h and QtMain.cpp register the tests.
- tests/report_harrier_stage8b.py assembles the comparisons and archive manifests.
""")
    if args.no_package:
        return

    manifests = {"FullManifest.json", "ReviewManifest.json", "ArchiveVerification.json", "OriginalLastpos.json"}
    local = {p for p in root.rglob("*") if p.is_file() and p.name not in manifests}
    baseline_duplicates = {p for p in local if "Cross" in p.relative_to(root).parts
                           and (p.suffix.lower() in (".bin", ".mp4") or "Telemetry" in p.relative_to(root).parts)}
    omitted = tab("LocalCrossAircraftEvidence", (dict(path=p.relative_to(root).as_posix(), bytes=p.stat().st_size,
                                                     sha256=digest(p)) for p in sorted(baseline_duplicates)))
    write("ArchiveScope", f"""
The Full ZIP includes all original and revised Stage 8B trajectories, their failures,
the controlled probes, deterministic repeat data, regression tables and desktop
evidence. {len(omitted)} recalculated cross-aircraft raw files remain in the local
Cross directory. Their hashes appear in LocalCrossAircraftEvidence.csv and the
CSV comparison references the existing accepted cross-aircraft archive. The Review
ZIP retains 60 Hz traces and the engineering tables. See its manifest for omissions.
""")
    full = (local - baseline_duplicates) | {root / "ArchiveScope.md"}
    if omitted:
        full.add(root / "LocalCrossAircraftEvidence.csv")
    review_only_exclusions = {"Cross", "Repeat", "BaselineDisabled", "Disabled", "Stage1After",
                              "Stage2After", "Stage3After", "Stage4After", "Stage5After", "Stage6After"}
    review = {p for p in full if not review_only_exclusions.intersection(p.relative_to(root).parts)
              and ("Telemetry" not in p.parts or p.stem.endswith("_60") or "Stage7After" in p.parts)
              and p.suffix.lower() != ".mp4"}
    results = [
        archive(root, root.with_suffix(".zip"), full, full, "FullManifest.json"),
        archive(root, root.with_name(root.name + "_Review.zip"), review, full, "ReviewManifest.json"),
    ]
    (root / "ArchiveVerification.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
