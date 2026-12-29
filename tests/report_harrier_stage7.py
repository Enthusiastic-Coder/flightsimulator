"""Produce the Stage 7 engineering report and independently verified archives."""

import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import mean, median, quantiles

from report_harrier_stage6 import archive, comparison, counts, rows, write_rows


def frame_measurements(root,live_ok):
    output = []
    for run, pattern in (("ReplayBefore","Harrier_Performance_*.csv"),
                         ("ReplayAfter","Harrier_Performance_*.csv"),
                         ("LiveScripted","Harrier_LivePerformance_*.csv")):
        if run=="LiveScripted" and not live_ok:
            continue
        for path in sorted((root / run).glob(pattern)):
            frames = [r for r in rows(path) if r["row"]=="frame" and float(r["interval_ms"] or "0")>0]
            if len(frames)<2:
                continue
            interval = [float(r["interval_ms"]) for r in frames]
            gpu = [float(r["frame_gpu_ms"]) for r in frames if r["frame_gpu_ms"]]
            first = frames[0]
            variant = int(path.stem.rsplit("_",1)[-1])
            output.append(dict(run=run,variant=variant,camera=first["camera"],airport=first["airport"],
                framebuffer=first["framebuffer"],viewport=first["viewport"],settings=first["settings"],
                sample_file=path.relative_to(root).as_posix(),frames=len(frames),fps=1000/mean(interval),
                median_ms=median(interval),p95_ms=quantiles(interval,n=20,method="inclusive")[18],
                p99_ms=quantiles(interval,n=100,method="inclusive")[98],gpu_samples=len(gpu),
                gpu_ms=mean(gpu) if gpu else "",
                frame_wall_ms=mean(float(r["frame_wall_ms"] or 0) for r in frames),
                physics_wall_ms=mean(float(r["physics_wall_ms"] or 0) for r in frames),
                instruments_wall_ms=mean(float(r["instrument_updates_wall_ms"] or 0) for r in frames)))
    return output


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root",type=Path)
    ap.add_argument("stage4",type=Path)
    ap.add_argument("stage5",type=Path)
    ap.add_argument("stage6",type=Path)
    ap.add_argument("--no-package",action="store_true")
    args=ap.parse_args()
    root, stage4, stage5, stage6 = (p.resolve(strict=True) for p in (args.root,args.stage4,args.stage5,args.stage6))
    status=(root/"Status.txt").read_text(encoding="utf-8-sig").splitlines()
    final_numeric="AfterReplayFix 0" in status and "RepeatReplayFix 0" in status
    after=root/("AfterReplayFix" if final_numeric else "After")
    repeat=root/("RepeatReplayFix" if final_numeric else "Repeat")

    def csv_out(name,data):
        write_rows(root/(name+".csv"),data)

    def doc(name,text):
        (root/(name+".md")).write_text(text.strip()+"\n",encoding="utf-8")

    def num(row,key):
        return float(row[key])

    authority=rows(root/"AuthorityBefore/HoverAuthorityTests.csv")
    csv_out("HoverAuthorityTests",authority)
    csv_out("VerticalForceBalance",authority)
    csv_out("ForceMomentConsistency",authority)
    dynamic=rows(after/"HoverDynamicSummary.csv")
    csv_out("HoverDynamicSummary",dynamic)
    groups={
        "VerticalSpeedResponse":("VS","DescentArrest"),
        "AltitudeHoldTests":("Altitude",),
        "HorizontalVelocityResponse":("ForwardDrift","LateralDrift","CombinedDrift","PilotTranslate"),
        "HoverPositionResponse":("Hover","CombinedDrift","PositionDisturbance","Crosswind","Headwind","Tailwind"),
        "HoverDisturbanceTests":("Crosswind","Headwind","Tailwind","GustTurbulence","PositionDisturbance"),
        "CombinedAuthorityTests":("CombinedAuthority","AltitudeInsufficient"),
        "LongDurationHover":("Hover30","Hover60","Hover120"),
        "VerticalDescentTests":("VSDescent","VSReverse","DescentArrest","Land"),
        "VerticalLandingTests":("Land","BounceStress","PartialContact"),
        "GroundInhibitionTests":("GroundInhibition","Land"),
        "BounceTests":("BounceStress","PartialContact","Land050","Land100"),
        "ManualTakeoverTests":("ManualThrottle","ManualNozzle","LandOverride","FocusLoss"),
        "ModeTransitionTests":("ManualNozzle","HoverReset","FocusLoss","LandAbort"),
    }
    descent_scores={}
    for name,prefixes in groups.items():
        selected=[r for r in dynamic if r["case"].startswith(prefixes)]
        if name in {"VerticalDescentTests","VerticalLandingTests"}:
            enriched=[]
            for r in selected:
                samples=rows(after/"Telemetry"/r["trace"])
                errors=[num(p,"vertical_mps")-num(p,"vertical_demand_mps") for p in samples
                        if num(p,"time_s")>3 and num(p,"active_mode")==4 and num(p,"vertical_demand_mps")<0]
                rms=mean(e*e for e in errors)**.5 if errors else ""
                enriched.append(dict(r,controlled_descent_samples=len(errors),controlled_descent_rms_mps=rms,
                                     controlled_descent_pass=int(bool(errors) and rms<=.25)))
                if errors:
                    descent_scores[r["trace"]]="Pass" if rms<=.25 else "No"
            selected=enriched
        csv_out(name,selected)
    csv_out("TouchdownResults",[r for r in dynamic if num(r,"first_touchdown_s")>=0])
    csv_out("ReactionThrustBudget",dynamic)
    csv_out("ControlSaturationTests",[r for r in dynamic if num(r,"saturation_s")>0])
    multi={r["case"] for r in dynamic if r["hz"]!="60"}
    csv_out("TimestepConvergence",[r for r in dynamic if r["case"] in multi])

    targets={
        "Stage1DragRegression":(stage4/"ScopeRevised",root/"Stage1After",{"DragCoefficientSweep.csv","FixedState.csv"}),
        "Stage2AerodynamicRegression":(stage4/"Stage2Revised",root/"Stage2After",None),
        "Stage3LateralRegression":(stage5/"Stage3Revised",root/"Stage3After",None),
        "Stage4NozzleRegression":(stage5/"Stage4Revised",root/"Stage4After",None),
        "Stage5ReactionRegression":(stage5/"After",root/"Stage5After",None),
        "Stage6AttitudeRegression":(stage6/"After",root/"Stage6After",None),
        "DisabledControllerRegression":(root/"Stage6Before",root/"Stage6After",None),
        "HoverAuthorityRegression":(root/"AuthorityBefore",root/"AuthorityAfter",None),
        "CrossAircraftRegression":(stage5/"RegressionFinal",root/"Cross",None),
        "DeterminismComparison":(after,repeat,None),
    }
    regressions={}
    for name,(left,right,subset) in targets.items():
        data=comparison(left,right,subset)
        csv_out(name,data)
        regressions[name]=counts(data)
    if final_numeric:
        data=comparison(root/"After",after)
        csv_out("ReplayIsolationNumericalRegression",data)
        regressions["ReplayIsolationNumericalRegression"]=counts(data)

    visual, replay=[], []
    airports=tuple(next((name for name in candidates if f"{name} 0" in status),candidates[-1])
                   for candidates in (("UiGibraltar","FinalGibraltar","VisualGibraltar"),
                                      ("VerifiedHeathrow","UiHeathrow","FinalHeathrow","VisualHeathrow")))
    visual_runs=tuple(dict.fromkeys((*airports,"FinalGibraltar","FinalHeathrow",
                                    "LiveScripted","ReplayBefore","ReplayAfter")))
    for name in visual_runs:
        if (root/name/"VisualVerification.csv").is_file():
            visual.extend(dict(r,run=name) for r in rows(root/name/"VisualVerification.csv"))
            replay.extend(dict(r,run=name) for r in rows(root/name/"ReplayCompatibility.csv"))
    csv_out("VisualVerification",visual)
    csv_out("ReplayCompatibility",replay)
    csv_out("TestManifest",[dict(test=r["case"],version=r["version"],hz=r["hz"],status=r["outcome"],trace=r["trace"])
                            for r in dynamic] +
            [dict(test=r["test"],version=r["run"],status=r["result"]) for r in visual] +
            [dict(test=line,version="Build or batch",status=line.rsplit(" ",1)[-1]) for line in status] +
            [dict(test="Human piloting and physical joystick hardware",version="Runtime",status="Not exercised")])
    perf=rows(after/"PerformanceComparison.csv")
    csv_out("PerformanceComparison",perf)
    attitude_perf=[dict(r,run=label) for label,folder in
                   (("Stage6 before","Stage6Before"),("Stage6 disabled regression","Stage6After"))
                   for r in rows(root/folder/"PerformanceComparison.csv")]
    csv_out("AttitudeAllocatorTiming",attitude_perf)
    frame=frame_measurements(root,"LiveScripted 0" in status)
    csv_out("FramePerformanceComparison",frame)

    def pick(name,version="Stage7",hz="60"):
        return next(r for r in dynamic if (r["case"],r["version"],r["hz"])==(name,version,hz))

    def flag(r,key):
        return "Pass" if r[key]=="1" else "No"

    principal=[]
    for case in ("VSZero","VSClimb","AltitudeCapture","AltitudeLarge","CombinedDrift","Hover30","Hover60","Hover120",
                 "Crosswind","GustTurbulence","AltitudeInsufficient","ManualThrottle","ManualNozzle",
                 "Land025","Land050","Land100","LandLight","LandHeavy","LandCrosswind","LandAbort","LandOverride","BounceStress"):
        for version in ("Stage6","Stage7"):
            r=pick(case,version)
            speeds=f"{num(r,'touchdown_vs_mps'):.2f}" if num(r,"first_touchdown_s")>=0 else "—"
            principal.append(f"| {case} | {version} | {r['outcome']} | {num(r,'final_alt_error_m'):+.2f} | "
                             f"{num(r,'drift_m'):.2f} | {num(r,'peak_attitude_error_deg'):.2f} | {speeds} | "
                             f"{flag(r,'attitude_pass')} / {flag(r,'altitude_pass')} / {flag(r,'position_pass')} | "
                             f"{descent_scores.get(r['trace'],'—')} / {flag(r,'touchdown_pass')} |")
    short_lines="\n".join(principal)
    margin=[]
    for r in authority:
        if (r["managed"]=="1" and r["lever_pct"]=="100" and r["nozzle_deg"]=="75"):
            margin.append(f"| {r['mass_kg']} | {r['alt_m']} | {num(r,'main_up_n')/1000:.2f} | "
                          f"{num(r,'reaction_up_n')/1000:+.2f} | {num(r,'margin_n')/1000:+.2f} | {num(r,'unmet_nm')/1000:.2f} |")
    margin_lines="\n".join(margin)
    def benchmark_pair(samples):
        return f"{median(samples):.2f} / {quantiles(samples,n=20,method='inclusive')[18]:.2f}"

    timing="\n".join(f"| {mode} | "+" | ".join(
        benchmark_pair([num(r,k) for r in perf if r["mode"]==mode]) for k in
        ("physics_step_us","physics_and_snapshot_us","tunnel_us","outer_controller_us"))+" |"
        for mode in ("Stage6","Vertical","Horizontal"))
    frames="\n".join(f"| {r['run']} | {r['camera']} | {r['variant']} | {r['frames']} | {r['fps']:.2f} | "
                     f"{r['p95_ms']:.2f} | {r['p99_ms']:.2f} |" for r in frame)
    cockpit_lines=[]
    for run in ("ReplayBefore","ReplayAfter"):
        samples=[r for r in frame if r["run"]==run and r["camera"]=="Cockpit"]
        if samples:
            cockpit_lines.append(f"| {run} | "+" | ".join(
                f"{mean(num(r,key) for r in samples):.2f}" for key in
                ("fps","frame_wall_ms","instruments_wall_ms","physics_wall_ms"))+" |")
    cockpit_timing="\n".join(cockpit_lines)
    stage7=[r for r in dynamic if r["version"]=="Stage7"]
    status_summary=dict(Counter(r["outcome"] for r in stage7))
    check_counts=dict(Counter(r["result"] for r in visual))
    regression_lines="\n".join(f"- {name} — {result}" for name,result in regressions.items())
    timestep=[]
    for name in sorted(multi):
        r=[pick(name,hz=hz) for hz in ("30","60","120","240")]
        alt=[num(p,"final_alt_error_m") for p in r]
        drift=[num(p,"drift_m") for p in r]
        td=[num(p,"first_touchdown_s") for p in r if num(p,"first_touchdown_s")>=0]
        timestep.append(f"| {name} | {max(alt)-min(alt):.4f} | {max(drift)-min(drift):.4f} | "
                        + (f"{max(td)-min(td):.4f} |" if td else "— |"))
    timestep_lines="\n".join(timestep)

    doc("ReferenceSources","""
# Reference sources

- The accepted Stage 6 archive supplies the before-change attitude and nozzle behaviour. The Stage 7 authority matrix uses the production simulator hardware model and the current ISA atmosphere.
- [NASA Glenn, Forces in a Climb](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/forces-in-a-climb/) provides the vertical and horizontal force-balance convention. Aircraft-specific values and gains in this report are simulator data.
""")
    doc("ControlArchitecture","""
# Control architecture

F11 writes explicit Harrier mode settings into the live aircraft. The physical nozzle feeder evaluates the outer controller before each production turbine step. The controller reads main-nozzle projection, ISA engine availability, atmospheric airspeed, ground-relative velocity, radial up, weight and upstream aerodynamic force. The previous feeder evaluation supplies the estimated reaction allocation loss and acceleration feedback. The feeder applies the computed lever only during the existing spool evaluation and retains the independent pilot command.

The vertical-speed and altitude loops command engine throttle. Horizontal velocity and position control rotate a bounded desired thrust vector into a quaternion reference for Stage 6. The original Stage 6 allocator, apertures, moments and physical thrust paths produce all movement. Stage 7 engages the accepted managed allocator while active. The default startup mode is Stage 5 and Stage 6 remains selectable on its own.
""")
    doc("ControllerParameters","""
# Provisional simulator parameters

| Parameter | Value |
|---|---:|
| Altitude-to-speed gain and speed limit | 0.26/s and ±1.5 m/s |
| Vertical speed proportional, integral and acceleration feedback | 0.92/s, 0.16/s², 0.72 |
| Feedback acceleration and integral limits | ±2.2 and ±0.8 m/s² |
| Automatic lever slew up and down | 24 and 22 percentage points/s |
| Manual throttle override | 1 percentage point from engagement |
| Position-to-velocity and velocity-to-acceleration gain | 0.28/s and 0.68/s |
| Commanded horizontal speed and acceleration | 2.5 m/s and 1.30 m/s² |
| Horizontal demand slew and orientation demand slew | 0.9 m/s² and 0.18 rad/s |
| Main attitude reference rotation limit | 0.23 rad |
| Stage 7 gate | Actual and commanded nozzle ≥74° for vertical modes, ≥81° for horizontal modes, TAS ≤30 m/s, upward projection ≥0.75 |
| Landing descent command bounds | 0.25–1.00 m/s |
| Descent at low clearance | Magnitude capped by 0.21 + 0.26 times positive wheel clearance in metres |
| Contact load threshold | 50 N on a physically resolved contacting wheel |

The throttle inverse uses the current production Pegasus profile, rating, ISA lapse, flight-idle state, fan work curve and lever exponent. Only the production engine generates thrust.
""")
    doc("HoverAuthorityAssessment",f"""
# Hover authority before Stage 7

The pre-change assessment contains {len(authority)} samples from 7,000, 8,000 and 8,800 kg. It uses actual nozzle geometry, two-axis tilt, horizontal and vertical winds, three heights, throttle sweeps and isolated angular disturbances. The table shows one demanding tilted condition at full throttle with the Stage 6 reserve enabled. A positive margin still leaves moment demand to reconcile.

| Mass kg | Height MSL m | Main upward kN | Reaction upward kN | Net vertical margin kN | Unmet moment kN·m |
|---:|---:|---:|---:|---:|---:|
{margin_lines}

Full throttle can be insufficient in tilted or high-altitude configurations. This is a bounded simulator force assessment. The wind cases use the accepted atmosphere and the engine retains its ISA temperature and pressure convention.
""")
    doc("HoverControlImplementation","""
# Hover control implementation

Altitude hold captures MSL at engagement unless an explicit MSL target is present. Vertical Speed Hold tracks its configured target. Required support is weight plus feedback acceleration, minus the measured upstream aerodynamic vertical component, plus the estimated reaction loss. The inverse solves the steady fan-work relation. The command slews and the engine retains its independent spool lag. The integral pauses when force or lever saturation prevents correction in the requested direction.

Horizontal feedback uses Earth-fixed position differences projected onto the tangent plane and measured ground velocity. Air-relative speed gates physical reaction authority. Processed mouse pitch and roll in Hover and Vertical Landing request horizontal velocity. Yaw remains a pilot rate input. Recentering captures the current horizontal position and slews the velocity demand toward the position-hold correction. The aircraft remains free in the integrator.
""")
    doc("VerticalLandingImplementation","""
# Vertical landing implementation

Vertical Landing requires explicit arming. The controller queries the same terrain interface and wheel patch geometry as the spring system. This initial implementation requires resolved, nearly level and stationary surfaces. The bounded descent profile slows near unloaded wheel clearance. A loaded resolved wheel latches touchdown and releases vertical position, horizontal position and attitude commands. The existing engine slews toward idle. Momentary contact loss leaves the latch intact. In other hover modes loaded contact latches ground inhibition until explicit rearming.

The full produced vertical force includes the later wheel drag and contact generators. The controller deliberately estimates airborne support ahead of that tier and leaves ground responses to the existing suspension. The isolated low-altitude tests retain the same spring and tyre models and use clearance rather than an airborne 30 m termination threshold.
""")
    doc("ManualOverrideBehaviour","""
# Manual override

Lever movement beyond one percentage point from the engagement command takes throttle immediately and latches override. The actual engine remains spool-limited. Selecting a different mode or resetting explicitly rearms the feature. An ineligible nozzle command inhibits the outer loops and slews the engine input back to the pilot command. Returning within the nozzle and speed envelope captures fresh references. Focus loss, inactive input, reset, pause and aircraft switching release airborne references. The touchdown latch survives momentary contact loss even when mouse input is unavailable. Cancel Landing returns to manual throttle under Stage 6 Attitude Hold.
""")
    doc("ControllerLimitations","""
# Limitations and Stage 8

There is no automatic transition schedule or ground-effect model. Assisting thrust cannot exceed the existing engine and nozzle authority. Arm indicators describe the selected mode while availability can remain inhibited or limited. A short fixed-state margin is conditional on attitude and rotation demand. Long-duration simulator hover and wheel contact have separate acceptance outcomes.

Stage 8 should first verify authority and pilot takeover while moving across the forward-to-vertical nozzle and airspeed gates. Stage 9 should investigate the suspension rebound and wheel-load spikes exposed by the bounce stress cases. The settings and figures are simulator engineering results.
""")
    doc("DataDictionary","""
# Data dictionary

CSV values use SI unless the heading explicitly uses degrees or percent. Stage6 rows use the matched initial state, Stage 6 Attitude Hold and its accepted managed allocation with Stage 7 disabled. Final-window RMS uses the last ten seconds of a completed trajectory. The separate landing descent statistic uses active descending samples after three seconds. A raw ground contact sequence lists changes in loaded-wheel count. Touchdown metrics refer to the first resolved wheel load over 50 N. Drift is measured from the initial position even for intended translation or recapture.

Altitude, attitude, position, speed and touchdown have independent acceptance flags. A trajectory marked Completed reached its duration. Acceptance can still fail. Early guard stops, intentional manual tests and unsupported flight are retained. Authority moments are actual simulator body axes. Force and budget residuals include production channel rounding.
""")
    doc("ExecutiveSummary",f"""
# Harrier Stage 7 executive summary

The outer controller adds opt-in vertical speed, altitude, hover and vertical landing modes. Stage 5 remains default. The final suite produced {len(stage7)} assisted trajectories with outcomes {status_summary}. Acceptance columns separate attitude, speed, altitude, position and touchdown. Review the heavy and high-altitude authority limits and the bounce traces before drawing conclusions about operational capability.
""")
    source_list="\n".join("- `"+n+"`" for n in
        ("HarrierHover.h","HarrierAssistance.h","AircraftEngineForceGenerator.cpp/.h",
         "AircraftEngineNozzleFeeder.cpp/.h","HarrierRigidBody.cpp/.h","AerodynamicDiagnosticsWindow.cpp/.h",
         "EngineDisplayRenderer.cpp/.h","QtSimulatorWindow.cpp","QtMain.cpp","FlightCalibration.cpp/.h",
         "CMakeLists.txt","tests/HarrierStage7Calibration.inl","tests/RuntimeFlowSmoke.h","tests/report_harrier_stage7.py"))
    doc("EngineeringReport",f"""
# Harrier Stage 7 hover and vertical landing

Stage 7 commands the existing throttle spool and supplies attitude references to the Stage 6 physical allocator. The Stage 5 default and independently selectable Stage 6 modes remain available. AcceptanceCriteria.md records the tolerances chosen before evaluating the controller.

## Combined authority

{len(authority)} fixed-state Stage 6 samples established the before-change envelope. The full-throttle 8,000 kg tilted test had +10.18 kN vertical margin at 300 m and −1.14 kN at 1,500 m. Additional rotational margin varied with attitude and thrust. The maximum elapsed-trajectory scalar budget discrepancy was {max(num(r,'max_budget_residual_n') for r in stage7):.5f} N. See HoverAuthorityAssessment.md for the detailed force projection and the remaining moment error.

## Principal trajectories

| Case | Build logic | Outcome | Final altitude error m | Drift m | Peak attitude error ° | First contact vertical m/s | Attitude / altitude / position | Controlled descent / touchdown |
|---|---|---|---:|---:|---:|---:|---|---|
{short_lines}

The final suite has {len(stage7)} assisted trajectories. Outcomes were {status_summary}. Vertically infeasible and manual-control episodes retain actual descent, saturation and drift. The landing-rate and load histories should be read with the resolved contact sequence and the separate bounce tests. The bounce stress case reached {num(pick('BounceStress'),'peak_wheel_load_n')/1000:.0f} kN peak load on one wheel. The ground-inhibition stress case reached {num(pick('GroundInhibition'),'peak_wheel_load_n')/1000:.0f} kN on one wheel. The preset touchdown criteria cover kinematics and final supported contact. They provide no wheel-load certification or suspension validation.

## Timestep comparison

Ranges are max minus min at 30, 60, 120 and 240 Hz.

| Case | Final altitude error range m | Drift range m | First loaded contact time range s |
|---|---:|---:|---:|
{timestep_lines}

## Build, regression and runtime

{regression_lines}

Runtime checkpoints were {check_counts}. The script uses the real Qt event loop and native replay format. Benchmarks and the TestManifest record actual completed checkpoints. Human piloting and physical joystick hardware were outside the scripted verification. Captured screenshots and native BINs are included when available. Historical BINs lack hover controller fields and the F11 replay readout marks them unavailable.

The initial Gibraltar visual run exposed a cached live Stage 6 reference after reopening a BIN. Replay never evaluated the live force controller. The replay entry path now clears the stale assistance reference and throttle handover state. The first Heathrow run also found the pre-existing parking fit could leave the Harrier hidden, which caused the recorder compatibility scan to skip it. The controlled Heathrow fixture explicitly selects the vehicle, enables its visibility and seeds the airborne test at 51.4706° N, 0.4619° W before checking the actual position. The parking geometry is outside this change.

The initial live benchmark attempts captured frames with inactive native mouse capture or neutral pickup. Those samples are excluded from frame-rate conclusions. The final harness injects a centred processed mouse sample after the normal input sampling step. Mode selection, flight-control dispatch, physics, engine spooling and rendering then use their normal live paths. Live capture eligibility requires an active controller at both ends of the timed window.

## Performance

Median / p95 microseconds over seven repeated isolated batch means. Production physics timing includes the Stage 6 attitude solver, allocation and engine where active. The standalone outer-loop benchmark excludes terrain queries and engine inverse. AttitudeAllocatorTiming.csv separately measures the reused Stage 6 controller and its combined engine/allocator path with Stage 7 disabled. The frame captures measure the actual rendering path. Live variants 0 and 2 use Stage 6. Live variants 1 and 3 use Stage 7 Hover.

| Mode | Physics step | Step plus flow snapshot | Wind Tunnel | Outer loop |
|---|---:|---:|---:|---:|
{timing}

| Run | Camera | Variant | Frames | FPS | p95 ms | p99 ms |
|---|---|---:|---:|---:|---:|---:|
{frames}

The moving cockpit captures show where the frame wall-time change occurred. The larger change was in instrument updates. The physics interval barely moved, and the GPU timings and draw counts in the raw captures were similar. The short captures do not isolate a stable performance cost from the Stage 7 controller, which is inhibited in replay.

| Moving cockpit run | FPS | Frame wall ms | Instrument updates ms | Physics wall ms |
|---|---:|---:|---:|---:|
{cockpit_timing}

## Changed source

{source_list}

The controller settings, risks and Stage 8 recommendation are documented in the adjacent engineering notes.
""")
    if args.no_package:
        return
    assert "Final build 0" in status and "Final verification CTest 0" in status
    assert set(regressions["DeterminismComparison"]) <= {"Identical","Wall-clock excluded"}
    assert all(set(values) <= {"Identical","Wall-clock excluded"} for values in regressions.values())
    top={p for p in root.iterdir() if p.is_file() and p.suffix in {".csv",".md",".txt",".log"}
         and not p.name.startswith("Lastpos")}
    full=top | {p for folder in (after.name,*visual_runs,"AuthorityBefore")
                for p in (root/folder).rglob("*") if p.is_file()}
    full |= {root / folder / "VisualVerification.csv" for folder in
             ("VisualGibraltar","VisualHeathrow","LiveBenchmark","FinalLiveBenchmark","LiveMeasured","LiveVirtual")
             if (root / folder / "VisualVerification.csv").is_file()}
    review=top | {p for p in full if p.parent.name in airports or p.name.startswith(
        ("VSZero_","AltitudeCapture_","AltitudeInsufficient_","CombinedDrift_","Hover120_","GustTurbulence_",
         "Land050_","Land100_","LandOverride_","BounceStress_","GroundInhibition_","ManualNozzle_",
         "Harrier_LivePerformance_","HoverAuthorityTests"))}
    results=[archive(root,root.with_suffix(".zip"),full,full,"ArchiveManifest.json"),
             archive(root,root.with_name(root.name+"_Review.zip"),review,full,"ReviewArchiveManifest.json")]
    (root/"ArchiveVerification.json").write_text(json.dumps(results,indent=2),encoding="utf-8")
    print(json.dumps(results,indent=2))


if __name__=="__main__":
    main()
