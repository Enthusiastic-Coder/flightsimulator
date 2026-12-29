"""Assemble and verify Harrier Stage 6 calibration evidence."""

import argparse
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path
from statistics import mean, median, quantiles
import zipfile


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def write_rows(path, data):
    fields = list(dict.fromkeys(key for row in data for key in row))
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(data)


def comparison(previous, current, subset=None):
    def paths(folder):
        return {p.relative_to(folder).as_posix() for p in folder.rglob("*.csv")}
    results = []
    for name in sorted(paths(previous) | paths(current) if subset is None else subset):
        a, b = previous / name, current / name
        if "performance" in name.lower() or "timing" in name.lower():
            results.append(dict(file=name, status="Wall-clock excluded"))
            continue
        before, after = (digest(p) if p.is_file() else "" for p in (a, b))
        state = "Identical" if before and before == after else "Missing" if not before or not after else "Different"
        results.append(dict(file=name, status=state, before_sha256=before, after_sha256=after))
    return results


def counts(data):
    return dict(Counter(row["status"] for row in data))


def archive(root, destination, selected, full, manifest_name):
    inventory = [
        dict(path=p.relative_to(root).as_posix(), bytes=p.stat().st_size, sha256=digest(p))
        for p in sorted(selected)
    ]
    manifest = dict(entries=len(inventory)+1, files=inventory,
                    full_archive_only=sorted(p.relative_to(root).as_posix() for p in full-selected),
                    local_verification="Exact repeat CSVs and byte-identical archived regressions remain locally.")
    (root / manifest_name).write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    with zipfile.ZipFile(destination, "w", zipfile.ZIP_DEFLATED, compresslevel=5) as z:
        for record in inventory:
            z.write(root / record["path"], record["path"])
        z.write(root / manifest_name, manifest_name)
    with zipfile.ZipFile(destination) as z:
        assert z.testzip() is None
        assert len(z.infolist()) == manifest["entries"]
        assert set(z.namelist()) == {r["path"] for r in inventory} | {manifest_name}
        assert json.loads(z.read(manifest_name)) == manifest
        for record in inventory:
            name = record["path"]
            assert z.getinfo(name).file_size == record["bytes"]
            with z.open(name) as stream:
                assert hashlib.file_digest(stream, "sha256").hexdigest() == record["sha256"]
    return dict(path=str(destination), bytes=destination.stat().st_size, entries=manifest["entries"],
                crc="Pass", sizes="Pass", read_back="Pass", sha256="Pass", file_count="Pass")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("stage5", type=Path)
    parser.add_argument("stage4", type=Path)
    parser.add_argument("--no-package", action="store_true")
    args = parser.parse_args()
    root, stage5, stage4 = (p.resolve(strict=True) for p in (args.root, args.stage5, args.stage4))
    after = root / "After"
    status = (root / "Status.txt").read_text(encoding="utf-8-sig").splitlines()
    visual_run = "VisualFinal" if "VisualFinal 0" in status else "Visual"

    def csv_out(name, data):
        write_rows(root / (name + ".csv"), data)

    def report(name, value):
        (root / (name + ".md")).write_text(value.strip()+"\n", encoding="utf-8")

    dynamics = rows(after / "HoverDynamicSummary.csv")
    fixed = rows(after / "FixedStateValidation.csv")
    pilot = rows(root / "PilotMatrix/HoverDynamicSummary.csv")
    csv_out("HoverDynamicSummary", dynamics)
    csv_out("ForceMomentConsistency", fixed)
    groups = {
        "AngularRateResponse": ("PitchRate", "RollRate", "YawRate"),
        "AttitudeCaptureTests": ("Capture",),
        "AttitudeHoldResponse": ("Capture", "Hold"),
        "ManualTakeoverTests": ("PitchPulse", "RollPulse", "YawPulse", "SmallPulse", "Reversal", "ModeInputReset"),
        "CombinedAxisResponse": ("Combined", "FullCombined"),
        "ThrustMarginTests": ("Idle", "Margin", "Combined", "FullCombined"),
        "ModeTransitionTests": ("ModeInputReset", "SpeedGate", "Forward", "Intermediate"),
        "NozzleTransitionTests": ("NozzleCycle", "Forward", "Intermediate", "SpeedGate"),
        "WindDisturbanceTests": ("Crosswind", "GustTurbulence"),
        "LongDurationStabilisation": ("Hold",),
    }
    for name, prefixes in groups.items():
        selected = [r for r in dynamics if r["case"].startswith(prefixes)]
        if name == "AngularRateResponse":
            enriched = []
            for r in selected:
                axis = {"Pitch":"x", "Yaw":"y", "Roll":"z"}[r["case"].split("Rate")[0]]
                sign = -1. if r["case"].endswith("Negative") else 1.
                samples = [float(p["rate_"+axis])*sign for p in rows(after / "Telemetry" / r["trace"])]
                enriched.append(dict(r, disturbance_axis=axis,
                                     reversal_overshoot_rad_s=max(0.,-min(samples)),
                                     sampled_axis_peak_rad_s=max(abs(sample) for sample in samples)))
            selected = enriched
        csv_out(name, selected)
    csv_out("ReactionThrustBudget", fixed)
    csv_out("VerticalForceBalance", [r for r in fixed if r["mode"] != "Stage5"])
    csv_out("ControlSaturationTests", [r for r in dynamics if float(r["saturation_s"])>0])
    multi_rate = {r["case"] for r in dynamics if r["hz"]!="60"}
    csv_out("TimestepConvergence", [r for r in dynamics if r["case"] in multi_rate])
    csv_out("ReservePolicyPilotComparison", [dict(r, policy=policy) for policy, source in
             (("Strict support floor", pilot), ("Bounded recovery", dynamics)) for r in source
             if r["budget"]=="Managed" and r["case"] in {"Combined", "FullCombined", "Idle", "MarginLow"}])
    regression_inputs = {
        "Stage1DragRegression": (stage4 / "ScopeRevised", root / "Stage1After", {"DragCoefficientSweep.csv", "FixedState.csv"}),
        "Stage2AerodynamicRegression": (stage4 / "Stage2Revised", root / "Stage2After", None),
        "Stage3LateralRegression": (stage5 / "Stage3Revised", root / "Stage3After", None),
        "Stage4NozzleRegression": (stage5 / "Stage4Revised", root / "Stage4After", None),
        "Stage5ReactionRegression": (stage5 / "After", root / "Stage5After", None),
        "DisabledControllerRegression": (root / "Stage5Before", root / "Stage5After", None),
        "CrossAircraftRegression": (stage5 / "RegressionFinal", root / "Cross", None),
        "DeterminismComparison": (after, root / "Repeat", None),
    }
    regressions = {}
    for name, (before, revised, subset) in regression_inputs.items():
        check = comparison(before, revised, subset)
        csv_out(name, check)
        regressions[name] = counts(check)

    perf = rows(after / "PerformanceComparison.csv")
    csv_out("PerformanceComparison", perf)
    replay_perf = []
    for build, folder, variants in (("Stage5 archive", stage5 / "ReplayBenchAfter", (0,7)),
                                    ("Stage5 fresh", root / "ReplayStock", (0,7)),
                                    ("Stage6", root / "ReplayBenchFinal", range(6))):
        for index in variants:
            path = folder / f"Harrier_Performance_{index}.csv"
            if not path.is_file():
                continue
            frames = [r for r in rows(path) if r["row"]=="frame" and float(r["interval_ms"] or "0")>0]
            if len(frames)<2:
                continue
            intervals = [float(r["interval_ms"]) for r in frames]
            gpu = [float(r["frame_gpu_ms"]) for r in frames if r["frame_gpu_ms"]]
            first=frames[0]
            replay_perf.append(dict(build=build,variant=index,camera=first["camera"],airport=first["airport"],
                framebuffer=first["framebuffer"],viewport=first["viewport"],settings=first["settings"],
                frames=len(frames), fps=1000/mean(intervals), median_ms=median(intervals),
                p95_ms=quantiles(intervals,n=20,method="inclusive")[18],
                p99_ms=quantiles(intervals,n=100,method="inclusive")[98],gpu_samples=len(gpu),
                mean_gpu_ms=mean(gpu) if gpu else ""))
    csv_out("ReplayPerformanceComparison", replay_perf)
    visual = []
    replay = []
    for name in (visual_run, "ReplayBenchFinal"):
        if (root / name / "VisualVerification.csv").is_file():
            visual.extend(dict(r, run=name) for r in rows(root / name / "VisualVerification.csv"))
            replay.extend(dict(r, run=name) for r in rows(root / name / "ReplayCompatibility.csv"))
    heathrow = root / "HeathrowApproach.log"
    if heathrow.is_file():
        for line in heathrow.read_text(encoding="utf-8-sig",errors="replace").splitlines():
            values=line.split(",")
            if len(values)==10 and values[0]=="EGLL" and "Harrier" in values[1]:
                visual.append(dict(aircraft="Harrier",run="HeathrowApproach",test=values[2],
                                   result="PASS" if values[-1]=="1" else "FAIL"))
    csv_out("VisualVerification", visual)
    csv_out("ReplayCompatibility", replay)
    csv_out("TestManifest", [dict(test=r["case"], mode=r["mode"], budget=r["budget"], hz=r["hz"], status=r["status"],
                                  trace=r["trace"]) for r in dynamics] +
            [dict(test=r["test"],mode=r["run"],status=r["result"]) for r in visual] +
            [dict(test=line,mode="Build or batch",status=line.rsplit(" ",1)[-1]) for line in status] +
            [dict(test="Physical joystick hardware and human piloting",mode="Runtime",status="Not exercised"),
             dict(test="Full assisted Heathrow sequence",mode="Runtime",status="Not exercised"),
             dict(test="Onscreen assisted live-flight FPS",mode="Performance",status="Not measured")])

    def pick(case, mode, budget="Unmanaged", hz="60"):
        return next(r for r in dynamics if (r["case"], r["mode"], r["budget"], r["hz"]) == (case, mode, budget, hz))

    def numeric(r, key):
        return float(r[key])

    def row(case, mode, budget):
        r = pick(case, mode, budget)
        return f"| {case} | {mode} {budget} | {r['status']} | {numeric(r,'elapsed_s'):.2f} | " + " | ".join(
            f"{numeric(r,k):.2f}" for k in ("end_attitude_deg","delta_alt_m","peak_reaction_n","reserve_s")) + " |"

    comparison_lines = "\n".join(row(case, mode, budget) for case in
        ("OpenLoop","RollRate","Capture","Combined","Idle","Hold30","Hold60","Hold120")
        for mode, budget in (("Stage5","Unmanaged"),("Rate","Unmanaged"),("Attitude","Unmanaged"),("Attitude","Managed"))
        if case!="OpenLoop" or mode=="Stage5")
    support_labels = {"2": "8,800 kg at reference throttle", "3": "8,000 kg at idle",
                      "4": "8,000 kg at full throttle"}
    support_lines = "\n".join(
        f"| {support_labels[r['case']]} | {r['mode']} | " +
        " | ".join(f"{numeric(r,k)/1000:.2f}" for k in ("engine_n","delivered_n","main_n","produced_margin_n"))+" |"
        for r in fixed if r["case"] in support_labels and r["mode"] in ("Stage5","Attitude"))
    timing_lines = "\n".join(f"| {mode} | "+" | ".join(
        f"{median(numeric(r,key) for r in perf if r['mode']==mode):.2f}" for key in
        ("live_integrated_us","integrated_with_snapshot_us","tunnel_us","controller_only_us","feeder_including_allocator_us"))+" |"
        for mode in ("Stage5","Rate","Attitude"))
    replay_lines = "\n".join(
        f"| {r['build']} | {r['camera']} | {r['frames']} | {r['fps']:.2f} | {r['p95_ms']:.2f} | {r['p99_ms']:.2f} |"
        for r in replay_perf)
    reproduction = "\n".join(f"- {name} — {result}" for name, result in regressions.items())
    outcome = counts(dynamics)
    saturated = sum(numeric(r,"saturation_s")>0 for r in dynamics)
    convergence = []
    for case in sorted(multi_rate):
        tests = [pick(case,"Attitude","Managed",hz) for hz in ("30","60","120","240")]
        angle = [numeric(r,"end_attitude_deg") for r in tests]
        impulse = [numeric(r,"reaction_impulse_ns") for r in tests]
        height = [numeric(r,"delta_alt_m") for r in tests]
        convergence.append(f"| {case} | {min(angle):.3f}–{max(angle):.3f} | "
                           f"{min(impulse):.0f}–{max(impulse):.0f} | {min(height):.2f} to {max(height):.2f} |")
    convergence_lines = "\n".join(convergence)
    settling = [numeric(pick("RollRate",mode),"settling_to_0p02_s") for mode in ("Stage5","Rate","Attitude")]
    report("ControlArchitecture", """
# Harrier Stage 6 control architecture

The existing physical joystick and processed mouse commands feed the Stage 5 allocator at the production force-generator evaluation. Stage 5 remains the default. Assisted modes blend over 0.35 s. The actuator and spool follow their existing schedules. When input becomes unavailable, assistance releases its references. The mode selection belongs to the live aircraft and starts at Stage 5 each session.

The aircraft body axes are +X right, +Y up and −Z forward. Positive body X pitches up. Positive simulator Y is nose-left yaw. Positive pilot roll maps to negative body Z. The controller commands body angular acceleration and uses the physical component inertias to compute requested moments. The existing projected lever arms and signed reaction-nozzle channels turn those demands into real forces. Production records each element at its authored station.
""")
    report("ControllerParameters", """
# Provisional simulator parameters

| Parameter | Value |
|---|---:|
| Pilot rate authority | 4°/s per axis |
| Centred to full pilot mix | 0.05 to 0.10 of normalized input |
| Rate feedback X/Y/Z | 6 / 5 / 5 per second |
| Attitude-to-rate gain | 1.25 per second |
| Assistance and reserve blend | 0.35 s |
| Partial manual-reference release time scale | 0.12 s at unit release intensity |
| Acceleration cap | 4.189 rad/s², the Stage 5 full pilot request cap |
| Speed authority | Existing quadratic falloff to 50 m/s CG TAS |
| Nominal support target | 95% projected weight |
| Managed total reaction share ceiling | 35% of available scalar thrust |
| Managed recovery allowance | Up to 8% scalar thrust when needed by the requested mix |

The gains and reserve parameters are simulator starting values. They are not measured AV-8B control or bleed-system data.
""")
    report("AttitudeHoldImplementation", """
# Quaternion attitude hold

The controller computes the principal rotation vector from the shortest-arc quaternion product of inverse current attitude and reference. The components are body-axis attitude errors. Driven axes release this error while the remaining axes continue to use the captured quaternion. The release is gradual in the small takeover band. Full pilot demand overrides its own axis. Centring captures that axis at the current orientation. The other axis components are retained by composing the updated rotation with the actual attitude. The controller has no integral state, altitude target or geographical target.

Capture is released at unusable reaction authority, on inactive or invalid input and on explicit reset. Re-entry captures the current attitude. Heading wrap and antipodal quaternion representations are covered by the focused tests. Body-axis capture is coupled in large compound rotations and does not imply three independent Euler angle holds.
""")
    report("ThrustBudgetManagement", """
# Thrust-budget management

The feeder begins with the actual engine output from the existing spool model. It projects the current main-nozzle directions and sequential nozzle fractions onto radial local up. The pre-feeder production accumulator supplies the aerodynamic force estimate after gravity is added back. The Harrier's gravity and aerodynamic surfaces run ahead of the feeder. Wheel aerodynamic drag and contact loads run in the later suspension tier and are outside the control estimate. The fixed-state report separately reconciles them with the full force balance. The candidate reaction mix contributes its actual signed projected force. The allocator blends between the baseline common scale and the managed scale. Both obey conservation of scalar allocated thrust.

A 35% reaction cap guarantees the main nozzles receive the remaining scalar output whenever the policy is fully engaged. The vertical target requests 95% weight support where the projected reaction mix allows it. The optional recovery allowance permits up to 8% of scalar output for proportional reaction control when the support target would otherwise severely curtail the mix. The managed policy reports the actual resulting vector and deficit. Maintaining attitude and maintaining vertical force can be incompatible. The pilot commands throttle and nozzle angle throughout.
""")
    report("ControllerLimitations", """
# Controller limitations

The existing simulator uses signed reaction channels and a common scalar propulsion allocation. Actual Pegasus pneumatic power and bleed-pressure maps were unavailable. Reserve management cannot guarantee vertical equilibrium and can trade vertical force against short-term rotational response. If nozzle angle, airspeed or engine state eliminates useful authority, physical motion continues.

The model targets attitude with no translation feedback and permits climb, descent or drift while attitude remains close to its capture. Stage 7 should validate the available joint vertical and rotational authority across height, speed and nozzle angle before adding vertical control. The historical 80.263 m/s approach limitation remains open.
""")
    report("ReferenceSources", """
# References

- The accepted Harrier Stage 5 numerical archive provides the primary calibration baseline. The archived Stage 4, Stage 3 and Stage 2 suites preserve earlier regression references.
- Quaternion attitude-error representation. [NASA NTRS, Linearizing feedforward/feedback attitude control](https://ntrs.nasa.gov/citations/19920046465).
- Projecting aerodynamic and thrust forces and comparing their vertical components with weight. [NASA Glenn, Forces in a Climb](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/forces-in-a-climb/).
""")
    report("DataDictionary", """
# Data dictionary

Raw traces use SI force, time, length and angular-rate units unless the header ends in deg. Scalar reaction and main allocations describe propulsion consumption. Projected support uses radial local up. A negative margin is a vertical-force deficit. The fixed-state estimated margin precedes the wheel-force tier. Stage 5 does not populate the new estimator fields. The produced margin includes all forces. In the trajectory CSVs, the aerodynamic-equivalent component is reconstructed from the full net force, weight and propulsion force and includes any later wheel contributions. Initial attitude deviation measures the shortest quaternion angle from the initial orientation. The hold error measures the captured quaternion's error in current body axes. Rate settling is the last sample above 0.02 rad/s when the run ended with at least 0.75 s under threshold.

The integrator uses each test's fixed requested rate. The raw export samples at nominally 20 Hz or at the closest integer step cadence. Requested moments precede authority and allocation scaling. Achievable moments include the gated common scale and physical projection. Delivered moments are the sum of actual reaction-nozzle moments. Archived Stage 5 does not record historical assistance fields. Wall-clock fields are excluded from deterministic hashes.
""")
    report("EngineeringReport", f"""
# Harrier Stage 6 angular-rate and attitude stabilisation

Stage 5 remains the default. Rate Stabilisation and Attitude Hold use the same physical reaction stations, actual-nozzle and airspeed authority gates and shared propulsion budget. The optional budget policy projects lift and thrust onto local up. The controller writes no direct rigid-body torque and issues no throttle, vertical flight path or position command.

## Dynamic results

| Case | Mode | Outcome | Elapsed s | End attitude change ° | Altitude change m | Peak reaction N | Reserve active s |
|---|---|---|---:|---:|---:|---:|---:|
{comparison_lines}

There are {len(dynamics)} revised trajectories. Outcomes were {outcome}. {saturated} encountered allocation saturation. Fixed-state validation includes 7,000/8,000/8,800 kg, idle, full throttle, airspeed gate and forward-nozzle checks. The maximum observed dynamic budget difference was {max(numeric(r,'max_budget_error_n') for r in dynamics):.5f} N. The maximum propulsion moment reconciliation difference was {max(numeric(r,'max_moment_error_nm') for r in dynamics):.3g} N·m.

The positive roll disturbance settled below 0.02 rad/s in {settling[0]:.2f} s with Stage 5, {settling[1]:.2f} s with Rate Stabilisation and {settling[2]:.2f} s with Attitude Hold at 60 Hz. Attitude Hold also reduced orientation drift after recentering. Rate-only control can still accumulate angular displacement under a sustained moment.

The strict reserve pilot run could remove all useful control authority when vertical support was marginal. The revised reserve permits a bounded recovery share. ReservePolicyPilotComparison.csv retains both outcomes and the related durations. Guard terminations are retained. Long-duration orientation results do not imply stationary hover.

| Fixed-state condition | Mode | Engine kN | Reaction kN | Main allocation kN | Vertical margin kN |
|---|---|---:|---:|---:|---:|
{support_lines}

The initial force-balance test compared a pre-suspension reserve estimate with the complete force accumulator. The wheel generators apply drag in a later tier even during airborne loading. Adding their measured contribution to the test reconciles the two values. No force order or wheel model changed.

The managed attitude cases below use matched physical-duration commands at 30, 60, 120 and 240 Hz.

| Case | Final attitude deviation ° | Reaction impulse N·s | Altitude change m |
|---|---:|---:|---:|
{convergence_lines}

## Regressions and determinism

{reproduction}

The existing native recorder schema, external cameras and instrument rendering paths remain in use. The automated cross-aircraft physics comparisons cover A320, A380, SR22 and the listed shared systems. Audi driving input was reviewed statically. Physical joystick hardware and human piloting were outside this scripted verification.

## Runtime checks

The Gibraltar runtime harness exercises the production simulator, F11 mode and nozzle controls, scripted mouse input, capture and manual takeover, flow display, BIN recording and seeking, all six forced exterior LODs and both export cameras. Both video exports have 24 decoded H.264 frames at 960×540. The first frames were inspected. Heathrow approach reset is a separate smoke test. The complete assisted visual sequence was scoped to Gibraltar. Checkpoint results are {dict(Counter(r['result'] for r in visual))}. See VisualVerification.csv and TestManifest.csv for actual run coverage.

The first repeated-replay harness captured all six timing windows and then interpreted its command-line switch as a legacy recording path. The harness now exits after the last benchmark variant. The retained performance comparison uses the clean rerun.

## Performance

Median microseconds across seven repeated batches on the calibrated build. Active physics timing uses the production integrator and force generators in isolated flight. Feeder timing includes engine output, controller and reaction allocation. The snapshot column includes the full step and flow snapshot. Standalone controller timing is a synthetic probe with fixed inputs. Onscreen live assisted FPS was not sampled.

| Mode | Active physics step | Step with snapshot | Wind Tunnel | Controller only | Feeder including allocator |
|---|---:|---:|---:|---:|---:|
{timing_lines}

The Stage 5 archive, fresh baseline build and Stage 6 harness use the same Gibraltar fixture and start time. The revised captures repeat three paused Chase and three moving Cockpit windows. These are short onscreen samples. Reaction forces are inhibited during replay.

| Build | Camera | Frames | FPS | p95 interval ms | p99 interval ms |
|---|---|---:|---:|---:|---:|
{replay_lines}

See ControllerLimitations.md for the distinction between simulator validation and real-aircraft calibration, and the Stage 7 recommendation.
""")
    report("ExecutiveSummary", f"""
# Harrier Stage 6 executive summary

The new optional modes improve attitude response where reaction authority is sufficient. Stage 5 remains the startup mode. There were {len(dynamics)} revised trajectories with outcomes {outcome}. The headroom policy uses projected vertical force and can restrict reaction response. It cannot guarantee stationary hover.
""")
    if args.no_package:
        return
    outputs = {"EngineeringReport.md","TestManifest.csv","DeterminismComparison.csv","VisualVerification.csv",
               "PerformanceComparison.csv","ReplayPerformanceComparison.csv","Build.log","CTest.log"}
    top = {p for p in root.iterdir() if p.is_file() and p.suffix in {".csv",".md",".txt",".log"}
           and not p.name.startswith("Lastpos")}
    assert outputs <= {p.name for p in top}
    assert len(replay_perf)>=10
    for camera in ("Chase","Cockpit"):
        matched = [r for r in replay_perf if r["camera"]==camera]
        assert len(matched)==5
        for key in ("airport","framebuffer","viewport","settings"):
            assert len({r[key] for r in matched})==1, f"Replay settings differ for {camera}: {key}"
    assert "Final build 0" in status and "Final visual build CTest 0" in status and "VisualFinal 0" in status
    assert set(regressions["DeterminismComparison"]) <= {"Identical","Wall-clock excluded"}
    assert all(set(statuses) <= {"Identical","Wall-clock excluded"} for statuses in regressions.values())
    full = top | {p for folder in ("After",visual_run,"ReplayBenchFinal") for p in
                  (root / folder).rglob("*") if p.is_file()}
    full |= {p for p in (root / "ReplayStock").glob("Harrier_Performance_*.csv")}
    full |= {p for p in (root / "ReplayBench").glob("*Verification.csv")}
    full |= {p for p in (root / "ReplayBench").glob("ReplayCompatibility.csv")}
    full |= {p for p in (root / "PilotMatrix").glob("*.csv")}
    full |= {p for p in (root / "Stage5Before").glob("*.csv") if p.name in
             {"ReactionForceConsistency.csv","HoverDynamicSummary.csv","OpenLoop_60.csv","NeutralRoll_60.csv"}}
    review = top | {p for p in full if p.parent.name==visual_run or
                    p.name.startswith(("Capture_","Combined_","Hold120_","OpenLoop_","ModeInputReset_","NozzleCycle_",
                                       "Harrier_Performance_","FixedStateValidation"))}
    results = [archive(root,root.with_suffix(".zip"),full,full,"ArchiveManifest.json"),
               archive(root,root.with_name(root.name+"_Review.zip"),review,full,"ReviewArchiveManifest.json")]
    (root / "ArchiveVerification.json").write_text(json.dumps(results,indent=2),encoding="utf-8")
    print(json.dumps(results,indent=2))


if __name__=="__main__":
    main()
