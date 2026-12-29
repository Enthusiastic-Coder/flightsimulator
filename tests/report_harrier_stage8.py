"""Assemble Harrier Stage 8 calibration evidence and verify both archives."""

import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import mean, median, quantiles

from report_harrier_stage6 import archive, comparison, rows, write_rows


def load(path):
    return rows(path) if path.is_file() else []


def matched(before, after):
    reference = {(r["case"], r["hz"]): r for r in before}
    for row in after:
        key = (row["case"], row["hz"])
        if key not in reference:
            continue
        yield (dict(case=key[0], hz=key[1])
               | {f"before_{k}": v for k, v in reference[key].items() if k not in ("case", "hz")}
               | {f"after_{k}": v for k, v in row.items() if k not in ("case", "hz")})


def frame_statistics(path):
    frames = [row for row in rows(path) if row["row"] == "frame"]

    def values(key):
        return [float(row[key]) for row in frames if row.get(key) not in ("", None)]

    interval = values("frame_interval_ms") or values("interval_ms")
    stats = {"frames": len(frames), "gpu_samples": len(values("frame_gpu_ms"))}
    if frames:
        stats |= {key: frames[0][key] for key in ("camera", "airport", "framebuffer", "viewport", "dpr",
                                                  "redraw_ms", "swap_interval", "settings")}
    if len(interval) > 1:
        tail = quantiles(interval, n=100, method="inclusive")
        stats |= {"fps": 1000 / mean(interval), "median_frame_ms": median(interval),
                  "p95_frame_ms": tail[94], "p99_frame_ms": tail[98]}
    for key in ("scene_thread_ms", "physics_wall_ms", "frame_gpu_ms", "instrument_updates_wall_ms",
                "gpu_pending", "scene_inclusive_wall_ms", "ui_inclusive_wall_ms"):
        samples = values(key)
        if samples:
            tail = quantiles(samples, n=100, method="inclusive") if len(samples) > 1 else [samples[0]] * 99
            stats |= {f"median_{key}": median(samples), f"p95_{key}": tail[94], f"p99_{key}": tail[98]}
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("stage7", type=Path)
    parser.add_argument("stage5", type=Path)
    parser.add_argument("--no-package", action="store_true")
    args = parser.parse_args()
    root, stage7, stage5 = (path.resolve(strict=True) for path in (args.root, args.stage7, args.stage5))

    def doc(name, content):
        (root / f"{name}.md").write_text(content.strip() + "\n", encoding="utf-8")

    def table(name, records):
        items = list(records)
        if items:
            write_rows(root / f"{name}.csv", items)
        return items

    statuses = [line for name in ("Status.txt", "RuntimeStatus.txt") if (root / name).is_file()
                for line in (root / name).read_text(encoding="utf-8-sig").splitlines() if line.strip()]
    revised_run = "FinalRevised" if "FinalRevised 0" in statuses else "Revised"
    repeat_run = "FinalRepeat" if "FinalRepeat 0" in statuses else "Repeat"
    hover_run = "FinalStage7" if "FinalStage7 0" in statuses else "Stage7After"
    manifest = [dict(test=line.rsplit(" ", 1)[0], status=line.rsplit(" ", 1)[-1], evidence="Process exit code")
                for line in statuses]
    dynamic = {key: load(root / key / "DynamicTransitionSummary.csv") for key in ("Before", "Disabled", revised_run)}
    comparisons = table("DynamicTransitionComparison", matched(dynamic["Disabled"], dynamic[revised_run]))
    original = table("OriginalTransitionBaselineComparison", matched(dynamic["Before"], dynamic["Disabled"]))
    exact_stock = sum(all(r[k] == r[k.replace("before_", "after_", 1)] for k in r if k.startswith("before_"))
                      for r in original)
    table("TimestepConvergence", sorted(comparisons, key=lambda r: (r["case"], int(r["hz"]))))
    groups = {
        "ForwardToVTOLTests": {"ForwardToVTOL"}, "VTOLToForwardTests": {"VTOLToForward"},
        "IntermediateNozzleTests": {"Intermediate"}, "TransitionReversalTests": {"Reversal"},
        "HoverEngagementTests": {"HoverCapture", "HoverTooFast"},
        "ManualTakeoverTests": {"HoverNozzleTakeover", "HoverThrottleTakeover"},
        "WindDisturbanceTests": {"Crosswind", "Headwind", "Tailwind", "VerticalWind", "GustTurbulence"},
        "ThrustMarginTests": {"InsufficientThrust", "VTOLToForward", "HoverCapture"},
    }
    for name, cases in groups.items():
        table(name, (r for r in comparisons if r["case"] in cases))
    table("ControlSaturationTests", (r for r in comparisons if float(r["after_saturated_s"]) > 0))
    table("NozzleTransitionTests", ({k: r[k] for k in
                                   ("case", "hz", "status", "maximum_nozzle_rate_deg_s", "mode_changes")}
                                  for r in dynamic[revised_run]))
    for run, cases in dynamic.items():
        manifest.extend(dict(test=r["case"], hz=r["hz"], status=r["status"],
                             evidence=f"{run}/Telemetry/{r['case']}_{r['hz']}.csv") for r in cases)

    authority = load(root / "Before/AuthorityEnvelope.csv")
    table("AuthorityGateCrossings", (r for r in authority if float(r["tas_m_s"]) in (49.9, 50., 50.1)))
    table("AerodynamicAuthority", ({k: r[k] for k in r if not k.startswith("reaction_")} for r in authority))
    table("ReactionAuthority", ({k: r[k] for k in r if not k.startswith("aero_d")} for r in authority))
    table("ForceMomentConsistency", (
        {k: r[k] for k in ("tas_m_s", "nozzle_deg", "mass_kg", "height_m", "power_pct", "aoa_deg",
                           "axis", "sign", "engine_n", "main_n", "budget_error_n", "arm_error_nm")} for r in authority
    ))
    def selected_traces():
        for run in ("Disabled", revised_run):
            for case in ("Intermediate", "Reversal", "Crosswind", "HoverCapture", "HoverNozzleTakeover"):
                for row in load(root / run / "Telemetry" / f"{case}_60.csv"):
                    yield dict(run=run, case=case, **row)

    traces = list(selected_traces())
    table("AxisBlendingTests", (
        {key: value for key, value in r.items() if key in ("case", "run", "time_s", "mode", "q_pa", "reaction_gate",
                                                          "nozzle_deg", "engagement", "limited") or
         key.startswith(("blend_", "aero_capacity_", "rc_capacity_", "request_", "estimated_delivered_"))}
        for r in traces
    ))
    table("ModeTransitionTests", (
        dict(case=r["case"], run=r["run"], time_s=r["time_s"], mode=r["mode"], hover_status=r["hover_status"],
             actual_nozzle_deg=r["nozzle_deg"], commanded_nozzle_deg=r["command_deg"], tas_m_s=r["tas_m_s"],
             vertical_margin_n=r["vertical_margin_n"], limited=r["limited"])
        for i, r in enumerate(traces) if i == 0 or any(
            r[k] != traces[i - 1][k] for k in ("case", "run", "mode", "hover_status"))
    ))
    table("ReactionThrustBudget", (
        {k: r[k] for k in ("case", "run", "time_s", "engine_n", "main_n", "reaction_n", "budget_error_n",
                          "vertical_margin_n")} for r in traces
    ))
    targets = [
        ("Stage1DragRegression", stage7 / "Stage1After", "Stage1After"),
        ("Stage2AerodynamicRegression", stage7 / "Stage2After", "Stage2After"),
        ("Stage3LateralRegression", stage7 / "Stage3After", "Stage3After"),
        ("Stage4NozzleRegression", stage7 / "Stage4After", "Stage4After"),
        ("Stage5ReactionRegression", stage7 / "Stage5After", "Stage5After"),
        ("Stage6AttitudeRegression", stage7 / "Stage6After", "Stage6After"),
        ("Stage7HoverLandingRegression", stage7 / "AfterReplayFix", hover_run),
        ("DisabledControllerRegression", root / "Stage7Before", hover_run),
        ("Stage7AuthorityRegression", stage7 / "AuthorityAfter", "Stage7Authority"),
        ("CrossAircraftRegression", stage5 / "RegressionFinal", "Cross"),
        ("DeterminismComparison", root / revised_run, repeat_run),
    ]
    if revised_run == "FinalRevised":
        targets.append(("TimingInstrumentationRegression", root / "Revised", revised_run))
    regressions = {}
    for name, baseline, revised in targets:
        if baseline.is_dir() and (root / revised).is_dir():
            results = table(name, comparison(baseline, root / revised))
            regressions[name] = dict(Counter(r["status"] for r in results))
    table("Stage7ReferenceMetrics", (r for r in load(root / hover_run / "HoverDynamicSummary.csv")
                                    if r["case"] in ("Hover120", "Land050", "AltitudeInsufficient")))

    visual, replay, rates = [], [], []
    for run in ("VisualGibraltar", "VisualHeathrow", "FinalVisualGibraltar", "FinalVisualHeathrow",
                "LiveBefore", "LiveAfter", "ReplayBefore", "ReplayAfter"):
        visual_results = load(root / run / "VisualVerification.csv")
        visual.extend(dict(r, run=run) for r in visual_results)
        replay.extend(dict(r, run=run) for r in load(root / run / "ReplayCompatibility.csv"))
        capture_key = "live_benchmark_capture" if run.startswith("Live") else "performance_capture"
        valid = [r["result"] == "PASS" for r in visual_results if r["test"] == capture_key]
        active = [r["result"] == "PASS" for r in visual_results if r["test"] == "live_benchmark_control_active"]
        for path in sorted((root / run).glob("Harrier_*Performance_*.csv")):
            ix = int(path.stem.split("_")[-1])
            case = (("Conventional", "Transition", "Hover")[ix % 3] if run.startswith("Live")
                    else ("Paused chase", "Moving cockpit")[ix % 2])
            eligible = ix < len(valid) and valid[ix] and (not active or ix < len(active) and active[ix])
            rates.append(dict(run=run, case=case, capture=ix, eligible=int(eligible), **frame_statistics(path)))
    table("VisualVerification", visual)
    table("ReplayCompatibility", replay)
    table("VideoVerification", load(root / "VideoDecode.csv"))
    table("FramePerformanceComparison", rates)
    timing = []
    for name in ("PhysicsTiming", "SnapshotTiming"):
        measures = load(root / "Timing" / f"{name}.csv")
        for case in ("Conventional", "Transition", "Hover"):
            for mode in ("Disabled", "Enabled"):
                selected = [r for r in measures if r["case"] == case and r["mode"] == mode]
                if not selected:
                    continue
                for metric in (key for key in selected[0] if key.endswith("_us")):
                    data = [float(r[metric]) for r in selected]
                    cuts = quantiles(data, n=100, method="inclusive")
                    timing.append(dict(case=case, mode=mode, metric=metric, samples=len(data),
                                       median_us=median(data), p95_us=cuts[94], p99_us=cuts[98]))
    table("PerformanceComparison", timing)
    manifest.extend(dict(test=r["test"], status=r["result"], evidence=r["run"]) for r in visual)
    manifest.append(dict(test="Physical joystick and human piloting", status="Not run", evidence="Scripted desktop tests"))
    table("TestManifest", manifest)

    perf_lines = []
    for case in ("Conventional", "Transition", "Hover", "Paused chase", "Moving cockpit"):
        left = [r for r in rates if r["case"] == case and r["run"].endswith("Before") and "fps" in r and r["eligible"]]
        right = [r for r in rates if r["case"] == case and r["run"].endswith("After") and "fps" in r and r["eligible"]]
        if not (left and right):
            continue

        def perf(key):
            if not all(key in r for r in left + right):
                return "—"
            return f"{mean(r[key] for r in left):.2f} → {mean(r[key] for r in right):.2f}"

        perf_lines.append(f"| {case} | {len(left)}/{len(right)} | {perf('fps')} | {perf('p95_frame_ms')} | "
                          f"{perf('median_physics_wall_ms')} | {perf('median_scene_thread_ms')} | "
                          f"{perf('median_frame_gpu_ms')} |")
    performance = "\n".join(perf_lines) or "| No complete matched captures | | | | | | |"
    timing_lines = []
    for case in ("Conventional", "Transition", "Hover"):
        before = {r["metric"]: r for r in timing if r["case"] == case and r["mode"] == "Disabled"}
        after = {r["metric"]: r for r in timing if r["case"] == case and r["mode"] == "Enabled"}
        for metric in before.keys() & after.keys():
            a, b = before[metric], after[metric]
            timing_lines.append(f"| {case} | {metric} | {a['median_us']:.2f} → {b['median_us']:.2f} | "
                                f"{a['p95_us']:.2f} → {b['p95_us']:.2f} | {a['p99_us']:.2f} → {b['p99_us']:.2f} |")
    component_times = "\n".join(sorted(timing_lines)) or "| No completed component timing run | | | | |"

    def pair(row, column):
        return f"{float(row[f'before_{column}']):.2f} → {float(row[f'after_{column}']):.2f}"

    trajectories = "\n".join(
        f"| {r['case']} | {r['before_status']} → {r['after_status']} | {pair(r, 'time_s')} | "
        f"{pair(r, 'height_m')} | {pair(r, 'max_rate_rad_s')} | {pair(r, 'min_vertical_margin_n')} |"
        for r in comparisons if r["hz"] == "60"
    )
    regression_text = "\n".join(f"- {name}. {counts}" for name, counts in regressions.items())
    ctest_log = root / ("CTestFinal.log" if "CTestFinal 0" in statuses else "CTest.log")
    ctest_result = next((line.strip() for line in ctest_log.read_text(encoding="utf-8-sig", errors="replace").splitlines()
                         if "tests passed" in line), "") if ctest_log.is_file() else ""
    budget = max([abs(float(r["budget_error_n"])) for r in authority]
                 + [float(r["max_budget_error_n"]) for r in dynamic[revised_run]] + [0.])
    rate = max((float(r["maximum_nozzle_rate_deg_s"]) for r in dynamic[revised_run]), default=0.)
    outcomes = dict(Counter(r["status"] for r in dynamic[revised_run]))
    visual_count = dict(Counter(r["result"] for r in visual))
    objective = f"""
An opt-in allocator splits a single moment demand across per-axis authority estimates.
Stage 5 remains the default. The existing engine, physical nozzles and hydraulics deliver the
forces. The original common baseline matched {exact_stock}/{len(original)} trajectories over
all archived CSV fields. Revised outcomes were {outcomes}. Matched repeat results
were {regressions.get("DeterminismComparison", {})}. Maximum scalar thrust residual was {budget:.5f} N.
"""
    doc("ExecutiveSummary", "# Harrier Stage 8\n" + objective)
    doc("EngineeringReport", f"""
# Harrier Stage 8 VTOL transition dynamics

{objective}

The stock forward-to-vectored case reached the attitude guard at 12.20 s while still at
79.49 m/s, above the reaction-control cutoff. In the reverse case, retraction removed projected
vertical support before aerodynamic lift picked up. It hit the ground buffer at 11.28 s.
The high-density-altitude 8,800 kg case continued losing altitude at full throttle.
These are untrimmed engineering trajectories with scripted throttle and nozzle steps.
The handover can remain continuous even when the trajectory cannot complete.

## Matched 60 Hz trajectories

| Case | Outcome before → after | Duration (s) | Final altitude (m) | Peak angular speed (rad/s) | Minimum vertical margin (N) |
| --- | --- | ---: | ---: | ---: | ---: |
{trajectories}

The maximum recorded nozzle actuator rate was {rate:.5f}°/s. Raw traces retain actual
nozzle angles, three axis weights, contributions, command vs actual deflection, moments,
engine spool and guards. Compare coarse and fine timesteps in the common period before a guard.
Stage 8 reduced or delayed some excursions and advanced other guard events. The reverse
case still loses vertical support. Completed timing windows alone do not establish a
forward-to-hover or hover-to-cruise trajectory.

The 60 Hz stationary seed captured hover in 0.033 s from an already eligible state. The
22 m/s armed seed never captured. The nozzle takeover command at 2.0 s released the hold
and it remained released after the nozzle was commanded back to 90°. The throttle takeover
at 4.0 s switched to the manual status. On the reverse seed at 3.10 s, actual nozzle was
11.83°, TAS 6.66 m/s and net vertical margin −59.42 kN. On the crosswind seed, the revised
controller completed the timed case but never reached eligible hover.

Across 30/60/120/240 Hz, the revised forward guard occurred at 21.400/21.500/21.533/21.554 s.
The reverse ground buffer occurred at 11.533/11.533/11.550/11.554 s. The stationary hover
ended between 299.87 and 299.88 m across all four. These comparisons describe convergence
at different step sizes. Byte-for-byte comparisons use matched step sizes.

## Regression and deterministic repeats

RelWithDebInfo CTest result. {ctest_result or 'See the recorded build and CTest logs.'}

{regression_text}

Stage7ReferenceMetrics.csv includes the accepted 120 s hover, nominal landing and infeasible
3,000 m reference. At 60 Hz, the verified hover returned 0.267 m final horizontal displacement,
0.060 m peak altitude error and 0.416° peak attitude error. Nominal first contact was 0.392 m/s
downward and all four wheels settled. Compare source CSVs via the SHA-256 tables.

## Desktop and performance

Scripted desktop check totals were {visual_count}. TestManifest.csv and VisualVerification.csv
list individual outcomes. Historical BINs do not contain transition controller telemetry.
The controller supplies no replay force. The saved screenshots and native recordings accompany
the two-airport checks. The Heathrow harness explicitly seeds an airborne fixture after aircraft
selection. Harrier parking placement was not validated by that run. VideoVerification.csv
contains full decoder status. Decoded cockpit and exterior representative frames were inspected.

| Workload | Captures A/B | FPS | Frame p95 (ms) | Physics median (ms) | Scene CPU median (ms) | GPU median (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
{performance}

Live A/B uses the same build and physical seeds with the switch off/on. Replay A/B uses the
untouched and revised executables at the matched native replay point. The existing FPS cap
applies. See separate instrument, simulation and render timing in FramePerformanceComparison.csv.
Failed capture eligibility checks retain their raw CSVs and are excluded from this comparison.
The measurements precede the addition of optional micro-timing probes. Those probes have no
clock reads in normal desktop use. A 5.50 FPS stock transition capture materially lowers the
mean of that group. Its other two runs were 9.54 and 10.12 FPS, overlapping the enabled range.
Replay frame rates also varied in the absence of any live controller work. The short desktop
captures do not isolate a reliable controller-driven change in FPS.

Isolated timings use matched fixed flight conditions and alternating before/after runs.
Authority timing includes the eligibility check. Reaction timing excludes the timed estimator
and blender. The snapshot timing includes the force step and captured flow frame used by
the diagnostics, separate from Qt widget painting. The timing hooks only read the clock when
the isolated harness requests profiling.

| Workload | Metric | Median (µs) | p95 (µs) | p99 (µs) |
| --- | --- | ---: | ---: | ---: |
{component_times}

## Outstanding verification

Physical joystick hardware and human piloting were outside the scripted checks. Validate
handling and the earlier guard events before adding any coordinated trajectory. Stage 9 retains
the previous 602 kN and 1,153 kN wheel-load findings. No real-aircraft validation is claimed.
Desktop Audi coverage exercises lifecycle selection and shutdown only. The native CTest
also verifies v6/v7/v8 decoding. The Harrier recordings reopened and inspected in the GUI were v8.
""")
    doc("ControlArchitecture", """
Only the Harrier feeder uses the new path. Actual engine spool and physical nozzle angle are
resolved before allocation. The Stage 6 rate or attitude controller supplies one moment
request. Existing hydraulics follow the surface request on the next step. The existing
reaction allocator and four physical main nozzles consume the actual engine output.
Replay clears the controller and uses the recorded physical channels. BIN schema is unchanged.
""")
    doc("AuthorityAssessment", """
Each independent ±5° production force probe reports all three body-axis moment changes.
Body X is pitch, Y is yaw and Z is roll. Pitch slopes in sampled axial flow span about
−1.31 to −1.69 N·m/Pa/deg, yaw about +0.102 to +0.108 and roll about −0.19 clean versus
−0.063 in the high-flap 8° case. The two test states vary both AoA and flap. Production
loads retain cross-coupling. The real aircraft envelope cannot be inferred from these probes.

At 35 m/s and 90° nozzle, the clean 8,000 kg, 300 m case has 728.9 Pa dynamic pressure.
The +5° surface probes yield primary moment changes of −4.775 kN·m for elevator,
+0.391 kN·m for rudder and −0.691 kN·m for aileron in body axes. Independent positive
reaction commands yield +51.59, +60.33 and +24.36 kN·m. These are separate probes.
At 49.9 m/s the reaction probes deliver 2.3, 2.7 and 1.1 N·m. All are zero at 50 m/s.
""")
    doc("ControlBlendingImplementation", """
For capacities A and R the achievable moment is bounded by ±(A + R) and shared by the
ratios A/(A + R) and R/(A + R). Physical reaction lever arms and the established actual
nozzle/speed gate bound R. The common Stage 6 thrust budget can scale delivered reactions
further. The F11 aerodynamic control contribution uses measured derivatives and actual
hydraulic angle. The reaction and total engine wrenches are production quantities.
""")
    doc("ControllerParameters", """
- Mode engagement ramps over 0.45 s at the physics timestep.
- Provisional travel is 15° elevator, 15° rudder and 5° aileron, within original limits.
- Signed pitch gains are −1.48 and −1.30 N·m/Pa/deg. Yaw varies +0.106 to +0.101 and roll
  −0.187 to −0.061 over the provisional flap schedule. The forward flow projection gate spans 0.76–0.97.
- Hover capture/retention require 85°/81° actual nozzle, 18/24 m/s maximum TAS, 3/6 m/s maximum
  horizontal ground speed, 1.5/3 m/s maximum vertical speed magnitude and 93/85% vertical projection.
  These also require sufficient current spool support and reaction authority with wheel contact clear.
""")
    doc("TransitionModeImplementation", """
Conventional and vectored labels have separate entry and exit thresholds around
intermediate flight. Hover Ready additionally requires the measured gates.
Hover Active requires an explicit Stage 7 mode. Loaded wheels or inactive pilot input
inhibit the assistance. Limited can coexist with a flight mode. Nozzle angle remains a pilot input.
""")
    doc("ManualOverrideBehaviour", """
Pilot throttle remains direct unless a deliberately selected Stage 7 mode takes it over.
Moving the throttle releases automatic hold through the existing override. A nozzle command
below 81° releases and latches hover override until reset or mode reselection. Current physical
spool and nozzle actuator dynamics still determine output. Input loss clears the assisted reference.
""")
    doc("ControllerLimitations", """
This allocator estimates primary-axis authority and does not solve full cross-axis
control effectiveness. It cannot supply missing aerodynamic or propulsive support, and
does not command automatic transition trajectories. Ground effect and the known Stage 9
wheel-load stress cases remain outside scope. The 80.263 m/s conventional approach
limitation was not tuned.
""")
    doc("ReferenceSources", """
- FlightSimulator HarrierStage7HoverLanding_20261229_190820_286.
- SharedAtmosphericWindCalibration_20261228_224736_252 and HarrierExteriorOptimisation_20261228_232659_280.
- Production code for Harrier geometry, actuator dynamics, force accumulation, Stage 5
  reaction control, Stage 6 thrust budgeting and Stage 7 hover guidance. Authority probes
  and thresholds are desktop engineering estimates.
""")
    doc("DataDictionary", """
Units are SI except _deg (degrees) and _pct (percent). Moment columns XYZ are in simulator
body axes. Height is MSL. Vertical margin is the total resultant projected along geographic
up. Budget residual is the scalar main plus reaction thrust minus engine output. Max moment
change is the largest observed inter-step delta in total body moment. Frame times are in ms.
Stage 8 allocation and estimated delivery describe the control-specific portion.
Hover status codes are 0 Off, 1 WaitingInput, 2 Nozzle, 3 Airspeed, 4 Surface, 5 Ground,
6 Manual, 7 Active, 8 Limited, 9 Touchdown and 10 Transition inhibited.
""")
    if args.no_package:
        return
    manifests = {"FullManifest.json", "ReviewManifest.json", "ArchiveVerification.json", "OriginalLastpos.json"}
    full = {p for p in root.rglob("*") if p.is_file() and p.name not in manifests}
    excluded = {"Cross", "Stage1After", "Stage2After", "Stage3After", "Stage4After", "Stage5After",
                "Stage6After", "Stage7Before", "Stage7After", "FinalStage7", "Repeat", "FinalRepeat"}
    if revised_run != "Revised":
        excluded.add("Revised")
    review = {p for p in full if not excluded.intersection(p.relative_to(root).parts)
              and ("Telemetry" not in p.parts or p.stem.endswith("_60")) and p.suffix.lower() != ".mp4"}
    verified = [
        archive(root, root.with_suffix(".zip"), full, full, "FullManifest.json"),
        archive(root, root.with_name(root.name + "_Review.zip"), review, full, "ReviewManifest.json"),
    ]
    (root / "ArchiveVerification.json").write_text(json.dumps(verified, indent=2), encoding="utf-8")
    print(json.dumps(verified, indent=2))


if __name__ == "__main__":
    main()
