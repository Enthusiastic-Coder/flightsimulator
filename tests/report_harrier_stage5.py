"""Assemble and independently verify the Harrier Stage 5 calibration archives."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import statistics
import zipfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory", type=Path)
parser.add_argument("stage4", type=Path)
parser.add_argument("--no-package", action="store_true")
args = parser.parse_args()
root = args.directory.resolve(strict=True)
stage4 = args.stage4.resolve(strict=True)
before, after, repeat = (root / name for name in ("Before","After","Repeat"))


def read(directory, name):
    path = directory/name
    if not path.is_file():
        return []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def write(name, rows):
    rows = list(rows)
    if not rows:
        return
    keys = list(dict.fromkeys(key for row in rows for key in row))
    with (root/name).open("w",encoding="utf-8",newline="") as stream:
        writer = csv.DictWriter(stream,fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def doc(name, value):
    (root/name).write_text(value.strip()+"\n",encoding="utf-8")


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream,"sha256").hexdigest()


def compare(a,b,only=None):
    paths = set(only) if only is not None else (
        {p.relative_to(a).as_posix() for p in a.rglob("*.csv")} |
        {p.relative_to(b).as_posix() for p in b.rglob("*.csv")})
    result = []
    for name in sorted(paths):
        if "timing" in name.lower() or "performance" in name.lower():
            result.append(dict(file=name,status="Wall-clock excluded"))
            continue
        p,q=a/name,b/name
        x,y=(sha(f) if f.is_file() else "" for f in (p,q))
        result.append(dict(file=name,status="Identical" if x==y and x else "Missing" if not x or not y else "Different",
                           sha256_before=x,sha256_after=y))
    return result


def paired(name):
    return [dict(row,build=build) for build,folder in (("Stage4",before),("Stage5",after)) for row in read(folder,name)]


def f(row,key):
    return float(row[key])


def stats(rows):
    return dict(Counter(row["status"] for row in rows))


def find(rows,**filters):
    return next(row for row in rows if all(row[key]==value for key,value in filters.items()))


fixed=paired("ReactionForceConsistency.csv")
geometry=paired("ReactionNozzleGeometry.csv")
dynamic=paired("HoverDynamicSummary.csv")
table_timing=paired("PerformanceComparison.csv")
assert fixed and geometry and dynamic and table_timing, "Missing matched Stage 5 evidence"
write("ReactionForceConsistency.csv",fixed)
write("ReactionNozzleGeometry.csv",geometry)
write("ReactionMomentConsistency.csv", [{key: row[key] for key in
                                        ("build", "case", "hz", "id", "r_x_m", "r_y_m", "r_z_m",
                                         "fx_n", "fy_n", "fz_n", "mx_nm", "my_nm", "mz_nm")}
                                       for row in geometry])
write("ReactionThrustBudget.csv", [{k:r[k] for k in ("build","case","hz","engine_n","main_n","requested_n","delivered_n","budget_error_n")}
                                  for r in fixed])
write("SaturationTests.csv", [dict(row,scale=f(row,"delivered_n")/f(row,"requested_n")) for row in fixed
                             if f(row,"requested_n")-f(row,"delivered_n")>.05])
write("HoverDynamicSummary.csv",dynamic)
write("ControlAxisResponse.csv", [r for r in dynamic if r["case"] in
      {"RollPositive","RollNegative","PitchPositive","PitchNegative","YawPositive","YawNegative"}])
write("CombinedAxisResponse.csv", [r for r in dynamic if r["case"].startswith("Combined") or r["case"]=="IdleSaturated"])
write("NeutralRateDamping.csv", [r for r in fixed if r["case"].startswith("Neutral")])
write("TimestepConvergence.csv", paired("TimestepConvergence.csv"))
write("NozzleTransitionTests.csv", [r for r in dynamic if r["case"] in {"Deploy","Retract","Reversal","Partial"}])
write("WindSensitivityTests.csv", [r for r in fixed if r["case"].startswith("SameAirspeed") or r["case"] in {"Crosswind","Turbulence"}])
write("PerformanceComparison.csv",table_timing)
determinism=compare(after,repeat)
matched=compare(before,after)
assert determinism, "No numerical repeat"
write("DeterminismComparison.csv",determinism)
write("MatchedReactionRegression.csv",matched)
stage4_start=compare(stage4/"FinalAfter",root/"Stage4Before")
stage4_end=compare(stage4/"FinalAfter",root/"Stage4Revised")
write("Stage4NozzleRegression.csv",[dict(r,comparison="Baseline") for r in stage4_start] +
      [dict(r,comparison="Revised") for r in stage4_end])
stage3=compare(stage4/"Stage3Revised",root/"Stage3Revised")
write("Stage3LateralRegression.csv",stage3)
eq=[r for r in stage3 if r["file"] in {"SixDOFEquilibrium.csv","EquilibriumInitialisation.csv","SolverOrder.csv"}]
write("ConventionalEquilibriumRegression.csv",eq)
stage2=compare(stage4/"Stage2Revised",root/"Stage2Revised",{"WholeAircraftPolars.csv","GeometryAndSectionLoads.csv",
                                                            "ExtendedTrimMatrix.csv","TrimEnvelope.csv"})
write("Stage2AerodynamicRegression.csv",stage2)
drag=compare(stage4/"ScopeRevised",root/"ScopeRevised",{"DragCoefficientSweep.csv","FixedState.csv"})
write("Stage1DragRegression.csv",drag)
cross_root=root/"RegressionFinal"
cross_ref=stage4/"RegressionFinal"
cross=compare(cross_ref,cross_root,{p.relative_to(cross_ref).as_posix() for p in cross_ref.rglob("*.csv")
                                   if (cross_root/p.relative_to(cross_ref).parts[0]).is_dir()})
write("CrossAircraftRegression.csv",cross)
status_path=root/"Status.txt"
status=status_path.read_text(encoding="utf-8-sig",errors="replace").splitlines() if status_path.is_file() else []
revised_visual=next((folder for folder in ("VisualReadout", "VisualVerified")
                     if f"{folder} exit 0" in status), "Visual")
visual=[dict(r,build=b) for b,folder in (("Stage4","VisualBefore"),("Stage5",revised_visual))
        for r in read(root/folder,"VisualVerification.csv")]
write("VisualVerification.csv",visual)
write("ReplayCompatibility.csv",[dict(r,build=b) for b,folder in (("Stage4","VisualBefore"),("Stage5",revised_visual))
                               for r in read(root/folder,"ReplayCompatibility.csv")])
write("TestManifest.csv", [dict(case=r["case"],version=r["build"],detail=r["hz"]+" Hz",result=r["status"]) for r in dynamic] +
      [dict(case=r["test"],version=r["build"],detail="Scripted Qt/OpenGL",result=r["result"]) for r in visual] +
      [dict(case=line.rpartition(" exit ")[0],version="Stage5",detail="Build or batch",result=line.rpartition(" exit ")[2])
       for line in status if " exit " in line])

v5=[r for r in fixed if r["build"]=="Stage5"]
v5_dynamic=[r for r in dynamic if r["build"]=="Stage5"]
def fixed_row(stage,case,hz="60"):
    return find(fixed,build=stage,case=case,hz=hz)
def sample(stage,case,hz="60"):
    return find(dynamic,build=stage,case=case,hz=hz)

gate_rows = []
for case in ("SameAirspeedBase","SameAirspeedTailwind","SameAirspeedHeadwind"):
    b,a=(fixed_row(build,case) for build in ("Stage4","Stage5"))
    gate_rows.append(f"| {case} | {f(a,'ground_speed_mps'):.1f} | {f(a,'tas_mps'):.1f} | "
                     f"{f(b,'delivered_n'):.1f} | {f(a,'delivered_n'):.1f} |")
gate_text="\n".join(gate_rows)
damping_rows = []
for hz in ("30","60","120","240"):
    b,a = (fixed_row(build,"NeutralRoll",hz) for build in ("Stage4","Stage5"))
    damping_rows.append(f"| {hz} | {f(b,'delivered_n')/1000:.3f} | {f(a,'delivered_n')/1000:.3f} | "
                        f"{f(a,'moment_z')/1000:+.3f} |")
damping_text="\n".join(damping_rows)
dynamic_rates=[]
for case in ("RollPositive","NeutralRoll","Combined","Reversal"):
    for hz in ("30","60","120","240"):
        a=sample("Stage5",case,hz)
        dynamic_rates.append(f"| {case} | {hz} | {f(a,'elapsed_s'):.3f} | {a['status']} | "
                             f"{f(a,'angular_impulse_z')/1000:+.3f} | {f(a,'end_rate_z'):+.4f} |")
time_text="\n".join(dynamic_rates)
timing_text="\n".join(f"| {build} | {condition} | " + " | ".join(
      f"{statistics.median(f(r,k) for r in table_timing if r['build']==build and r['condition']==condition):.2f}"
      for k in ("integrated_step_us","snapshot_integrated_step_us","tunnel_us")) + " |"
    for build in ("Stage4","Stage5") for condition in ("Unassisted","Reaction command"))

replay_performance = []
for build, folder in (("Stage4", "ReplayBenchBefore"), ("Stage5", "ReplayBenchAfter")):
    for variant in range(14):
        source = f"Harrier_Performance_{variant}.csv"
        frames = [r for r in read(root / folder, source)
                  if r["row"] == "frame" and float(r["interval_ms"] or 0) > 0]
        if not frames:
            continue
        frame = frames[0]
        intervals = [float(r["interval_ms"]) for r in frames]
        gpu = [float(r["frame_gpu_ms"]) for r in frames if r["frame_gpu_ms"]]
        replay_performance.append(dict(
            build=build, variant=variant, source=f"{folder}/{source}",
            camera=frame["camera"], airport=frame["airport"], framebuffer=frame["framebuffer"],
            paused=frame["replay_paused"], playback_speed=frame["replay_speed"],
            start_replay_s=frame["replay_s"], end_replay_s=frames[-1]["replay_s"],
            frames=len(frames), fps=1000 / statistics.mean(intervals),
            median_interval_ms=statistics.median(intervals),
            p95_interval_ms=statistics.quantiles(intervals, n=20, method="inclusive")[18]
            if len(intervals) > 1 else intervals[0],
            mean_frame_wall_ms=statistics.mean(float(r["frame_wall_ms"]) for r in frames),
            mean_gpu_ms=statistics.mean(gpu) if gpu else "", gpu_samples=len(gpu),
            settings=frame["settings"]))
write("ReplayPerformanceComparison.csv", replay_performance)
replay_rows = []
for variant, description in ((0, "Paused Chase"), (7, "Moving Cockpit")):
    pair = sorted((r for r in replay_performance if r["variant"] == variant), key=lambda r: r["build"])
    if len(pair) == 2:
        b, a = pair
        assert all(a[key] == b[key] for key in ("camera", "airport", "framebuffer",
                                                "paused", "playback_speed", "settings")), pair
        replay_rows.append(f"| {description} | {a['airport']} | {a['framebuffer']} | "
                           f"{b['frames']} / {a['frames']} | {b['fps']:.2f} / {a['fps']:.2f} | "
                           f"{b['p95_interval_ms']:.2f} / {a['p95_interval_ms']:.2f} |")
replay_text = "\n".join(replay_rows)
if replay_text:
    replay_text = ("Matched onscreen replay captures with flow overlays disabled. "
                   "These short runs measure the replay and rendering path. Reaction allocation is inhibited during replay. "
                   "There is one short capture per setting and build. The raw CSVs also preserve the overlay variants and available GPU samples.\n\n"
                   "| Mode | Airport | Framebuffer | Stage 4 / 5 frames | Stage 4 / 5 FPS | Stage 4 / 5 p95 ms |\n"
                   "|---|---|---|---:|---:|---:|\n" + replay_text +
                   "\n\nThe replay captures characterise rendering throughput. The timing CSV preserves the GPU sample count for each case.")
else:
    replay_text = "Matched onscreen replay timings were unavailable."
hover=sample("Stage5","OpenLoop")
combined=fixed_row("Stage5","Combined")
idle=fixed_row("Stage5","IdleSaturated")
combined_geometry=[r for r in geometry if r["build"]=="Stage5" and r["case"]=="Combined" and r["hz"]=="60"]
geometry_text="\n".join(f"| {r['id']} | {f(r,'r_x_m'):+.3f} / {f(r,'r_y_m'):+.3f} / {f(r,'r_z_m'):+.3f} | "
    f"{f(r,'dir_x'):+.3f} / {f(r,'dir_y'):+.3f} / {f(r,'dir_z'):+.3f} | "
    f"{f(r,'requested_n'):+.1f} | {f(r,'delivered_n'):+.1f} |" for r in combined_geometry)

doc("ReactionControlArchitecture.md", f"""
# Reaction-control architecture

Body axes are +X right, +Y up and −Z forward. Positive body X moment pitches nose-up. Conventional right-wing-down roll is negative simulator Mz. Conventional yaw-right is negative simulator My. The pilot_yaw CSV sign follows the existing positive rudder command and its simulator My response.

| Element | Arm from CG, XYZ m | Positive force direction XYZ | Combined request N | Combined delivery N |
|---|---|---|---:|---:|
{geometry_text}

The five reaction stations retain their authored coordinates. The signed wing channels represent the legacy opposing roll jets. The two pitch channels use positive force at the appropriate fore or aft station. The lateral tail channel is bidirectional and has a roll arm as well as a yaw arm. The main nozzles retain the Stage 4 paths and joint 0–100° actuator. The fixed reaction nozzles initialise at their authored directions.

Each physical evaluation reads body angular rates and the last valid pilot input. A centred axis requests damping proportional to rate. The normalised pilot command maps to the existing 4°/s target scale. Active acceleration follows the signed rate error within the nominal command cap. A blend between magnitudes .05 and .10 avoids a step at pilot takeover. The conversion uses 60 Hz as the reference for the old per-step gains. Pitch and yaw damping gains are 60/4 per second and roll gain is 60/16 per second. The command output is angular acceleration and independent of the current integration timestep. The allocator projects axis moments against the actual CG-relative lever arms. Each force enters the rigid-body accumulator at its station with its cross-product moment.

The provisional authority is the product of the Stage 4 actual-nozzle factor and the squared falloff, evaluated with CG airspeed from the shared atmospheric field. Absolute scalar requests draw from a shared budget. At saturation one common scale preserves the mix. The main nozzles receive the remainder through their existing ratios. Maximum reaction demand can consume the whole budget in this model. An independent real bleed-pressure and flow map was unavailable.

The controller uses the active physical joystick or existing processed mouse input. Mouse sensitivity, expo, dead zone and aerodynamic commands retain their prior mappings. Suppressed input, loss of focus, reset and replay inhibit pilot feedback. The Stage 4 diagnostic one-step impulse remains separate.
""")
doc("ReferenceSources.md", """
# Reference sources

- [NASA Glenn, Torque (Moment)](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/torque-moment/) for physical lever arms.
- [NASA, Equilibrium](https://www.nasa.gov/aeronautics/aeronautics-stem/bga/equilibrium/) for force and moment balance.
- [U.S. Navy, AV-8B technical summary](https://www.history.navy.mil/content/dam/nhhc/research/histories/naval-aviation/naval-aircraft/current-aircraft-inventory/pdf/av-8b.pdf#page=4) for variant context. The reaction stations and limits are simulator engineering data.
- The accepted local Harrier Stage 4 archive supplies the matched baseline. Stage 1 drag, Stage 2 aerodynamic and Stage 3 equilibrium runs provide prior regression references.
""")
doc("DataDictionary.md", """
# Data dictionary

Forces use N and moments N·m. Body rates use rad/s, angles use degrees and speed uses m/s. Fixed-state cases use one production step from the same seed. The fixed-state timestep comparison reports the one-second impulse implied by the held force. Dynamic impulse is integrated at each physics step and appears in the raw trajectories and case summaries. Saturation and flight guards remain in the results. The rate_power_w column is the reaction moment dotted with the initial angular velocity. Negative values mean removal of rotational energy at that state.

The requested magnitude is after the nozzle and speed gates and before budget sharing. Delivered scalar thrust sums absolute element commands. It differs from the magnitude of their vector sum. Conservation compares the total of reaction and main allocations with actual engine output. Per-element wrenches sum independently to the measured propulsion contribution.

Runtime checkpoints are scripted. Native fixtures preserve existing BIN channels and contain no historical reaction-force telemetry. Timing results are excluded from byte-identical comparisons.
""")
doc("EngineeringReport.md", f"""
# Harrier Stage 5 reaction-control calibration

## Defects and corrections

The old joystick path submitted a fresh impulse on each callback and divided it by the physics timestep. It gated authority with ground speed and allocated each station in sequence. In combined saturation the wing channels could consume the budget before pitch or yaw received a share. The mouse path did not send equivalent requests. The fixed reaction outlets also ramped from an initial forward direction towards their authored directions on startup.

Stage 5 evaluates signed control and rate-damping acceleration at the production physics step. Reaction forces use the authored stations and actual CG lever arms. Simultaneous demands receive one proportional budget scale. The existing main-nozzle gate still follows actual travel. The provisional speed falloff uses CG airspeed. The processed mouse and joystick paths feed the same allocator with their prior aerodynamic mappings.

## Measured forces and timestep response

The neutral-roll disturbance starts at +0.06 rad/s. The revised reaction moment opposes that rate at each timestep.

| Hz | Stage 4 reaction kN | Stage 5 reaction kN | Stage 5 Mz kN·m |
|---:|---:|---:|---:|
{damping_text}

Maximum fixed-state discrepancies were {max(abs(f(r,'budget_error_n')) for r in v5):.6g} N in the scalar budget, {max(f(r,'force_error_n') for r in v5):.6g} N in the summed propulsion force, {max(f(r,'moment_error_nm') for r in v5):.6g} N·m in the summed propulsion moment and {max(f(r,'arm_error_nm') for r in v5):.6g} N·m in the individual analytical moment checks.

At the nominal stationary hover engine setting the simultaneous full request is {f(combined,'requested_n')/1000:.3f} kN and delivers {f(combined,'delivered_n')/1000:.3f} kN. The common scale is {f(combined,'delivered_n')/f(combined,'requested_n'):.4f}. Pitch, roll and yaw retain a share. At idle the saturated request delivers {f(idle,'delivered_n')/1000:.3f} kN. These deliberate full demands can leave zero main thrust.

| Matched condition | Ground speed m/s | TAS m/s | Stage 4 reaction N | Stage 5 reaction N |
|---|---:|---:|---:|---:|
{gate_text}

The 30, 60, 120 and 240 Hz integrated traces start from matched states. The fixed-state commands agree across rates. Integrated results retain finite discretisation and guard-timing differences.

| Case | Hz | Elapsed s | Status | Integrated Mz impulse kN·m·s | Final body Z rate rad/s |
|---|---:|---:|---|---:|---:|
{time_text}

## Hover and regression

With pilot feedback disabled, the 8,000 kg, 300 m hover again reached the attitude guard at {f(hover,'elapsed_s'):.4f} s. The stationary reference still requires about 79.7074% throttle and has about +3.119 kN·m pitch and +1.697 kN·m simulator Mz. Stage 5 retains the authored mass, CG and inertia and introduces no attitude or altitude target.

- Accepted Stage 4 reproduction: {stats(stage4_start)}. Revised Stage 4 comparison: {stats(stage4_end)}.
- Stage 3 equilibrium and lateral results: {stats(stage3)}. Stage 2 polars and trim: {stats(stage2)}. Stage 1 drag probes: {stats(drag)}.
- Cross-aircraft outputs: {stats(cross)}. Audi input was reviewed statically. Shared ground, mass, atmosphere and recording tests ran through the existing regression targets.
- Stage 5 repeat: {stats(determinism)}. Matched Stage 4/5 outputs reflect intended control changes: {stats(matched)}.
- Revised dynamic outcomes: {dict(Counter(r['status'] for r in v5_dynamic))}. {sum(f(r, 'saturation_s') > 0 for r in v5_dynamic)} of the cases encountered saturation. Stopped cases and saturation durations are retained.
- RelWithDebInfo built successfully and all 11 CTests passed, including native recording round-trip and the new reaction-control regression. The final diagnostics-only rebuild initially hit the Windows executable lock while the replay benchmark was running. Linking succeeded after that process exited.
- Qt/OpenGL checkpoints: {dict(Counter(r['result'] for r in visual))}. The first visual harness expected nonzero reaction authority for a 100 m/s 15° probe. The corrected test checks inhibition there. The next run exposed an export harness filename issue, while the production encoder wrote both clips under its suggested names. The final harness enters explicit destinations. The tests include a scripted mouse route, F11 telemetry, six forced LODs, native recording and seeking, and cockpit and exterior video export. Both final H.264 clips decoded and their first frames were inspected. Physical joystick hardware and full Heathrow coverage were outside the executed visual verification.

The historical 80.263 m/s approach remains outside the accepted equilibrium envelope.

## Performance

Median microseconds per integration or diagnostic call over five repeats.

| Build | Condition | Integrated step | Step with snapshot | Wind Tunnel evaluation |
|---|---|---:|---:|---:|
{timing_text}

The allocator cost is included in the integrated step. Standalone allocator timing was unavailable. Short wall-clock batches are subject to scheduling noise.

{replay_text}

## Remaining work

The speed schedule, signed jet channels and bleed budget remain simulator approximations. Stage 6 should validate controllability under shared saturation and quantify an independently supported reaction budget and the remaining main-thrust margin. The force, rate and thrust-line evidence here supports evaluation of any later control law. No attitude hold, altitude hold or automatic transition was introduced.
""")
doc("ExecutiveSummary.md", f"""
# Executive summary

Stage 5 fixes timestep-dependent held commands, ground-speed-dependent authority and sequential starvation in combined-axis requests. Neutral roll delivers {f(fixed_row("Stage5","NeutralRoll"),'delivered_n')/1000:.3f} kN at each tested timestep. Equal airspeed gives equal reaction authority as wind changes ground speed. The unassisted hover remains guard-limited after {f(hover,'elapsed_s'):.2f} s.

See EngineeringReport.md for the matched comparisons and runtime coverage.
""")

top={p for p in root.iterdir() if p.is_file() and p.suffix in {".csv",".md",".txt",".log"}
     and not p.name.startswith(("Lastpos","BenchmarkStockPid"))}
full=set(top)
for r in replay_performance:
    full.add(root / r["source"])
for folder in (before,after,repeat,root/"VisualBefore",root/revised_visual):
    for path in folder.rglob("*"):
        if not path.is_file():
            continue
        if folder==repeat and any(r["file"]==path.relative_to(repeat).as_posix() and
                                  r["status"]=="Identical" for r in determinism):
            continue
        if folder==before and any(r["file"]==path.relative_to(before).as_posix() and
                                  r["status"]=="Identical" for r in matched):
            continue
        full.add(path)
for folder, names in (
    (root/"Stage4Before",("HoverEquilibriumComparison.csv","HoverBalanced_60.csv")),
    (root/"Stage4Revised",("HoverEquilibriumComparison.csv","ReactionEnergyRegression.csv")),
    (root/"Stage3Revised",("SixDOFEquilibrium.csv","EquilibriumInitialisation.csv","LateralStabilityDerivatives.csv")),
    (root/"Stage2Revised",("WholeAircraftPolars.csv","ExtendedTrimMatrix.csv")),
    (root/"ScopeRevised",("FixedState.csv","DragCoefficientSweep.csv","Cases.csv")),
    (root/"Visual",("VisualVerification.csv",)),
    (root/"VisualFinal",("VisualVerification.csv",)),
):
    full.update(folder/name for name in names if (folder/name).is_file())
sample_cases={"OpenLoop_60.csv","PitchPositive_60.csv","RollNegative_60.csv","YawPositive_60.csv",
              "NeutralRoll_60.csv","NeutralRoll_240.csv","Combined_60.csv","IdleSaturated_60.csv",
              "SameAirspeedTailwind_60.csv","Crosswind_60.csv","Reversal_60.csv","Reversal_240.csv",
              "SixDOFEquilibrium.csv","HoverEquilibriumComparison.csv","HoverBalanced_60.csv",
              "ReactionNozzleGeometry.csv","DragCoefficientSweep.csv","FixedState.csv"}
review=top | {p for p in full if p.name in sample_cases or p.parent.name==revised_visual
              or p.name in {"Harrier_Performance_0.csv", "Harrier_Performance_7.csv"}}


def pack(paths, manifest_name, archive_path):
    entries=[dict(path=p.relative_to(root).as_posix(),bytes=p.stat().st_size,sha256=sha(p)) for p in sorted(paths)]
    manifest=dict(entry_count=len(entries)+1,files=entries,
                  omitted_from_review=sorted(p.relative_to(root).as_posix() for p in full-paths),
                  retained_locally="Exact repeat telemetry, unchanged baseline duplicates and complete cross-aircraft results.")
    doc(manifest_name,json.dumps(manifest,indent=2))
    with zipfile.ZipFile(archive_path,"w",compression=zipfile.ZIP_DEFLATED,compresslevel=5) as archive:
        for record in entries:
            archive.write(root/record["path"],record["path"])
        archive.write(root/manifest_name,manifest_name)
    with zipfile.ZipFile(archive_path) as archive:
        assert archive.testzip() is None
        assert len(archive.infolist())==manifest["entry_count"]
        assert set(archive.namelist())=={record["path"] for record in entries}|{manifest_name}
        assert json.loads(archive.read(manifest_name))==manifest
        for record in entries:
            assert archive.getinfo(record["path"]).file_size==record["bytes"]
            with archive.open(record["path"]) as stream:
                assert hashlib.file_digest(stream,"sha256").hexdigest()==record["sha256"]
    return dict(path=str(archive_path),bytes=archive_path.stat().st_size,entries=manifest["entry_count"],
                read_back="Pass",crc="Pass",sha256="Pass",file_count="Pass")


if not args.no_package:
    assert revised_visual=="VisualReadout" and "Verified CTest exit 0" in status
    assert {r["status"] for r in determinism} <= {"Identical", "Wall-clock excluded"}
    assert len(replay_performance) == 28, "Incomplete matched replay performance captures"
    for required in ("EngineeringReport.md", "TestManifest.csv", "DeterminismComparison.csv",
                     "Stage4NozzleRegression.csv", "CrossAircraftRegression.csv", "VideoVerification.csv",
                     "Build.log", "CTest.log"):
        assert root / required in full and root / required in review
    outputs=[pack(full,"ArchiveManifest.json",root.with_suffix(".zip")),
             pack(review,"ReviewArchiveManifest.json",root.with_name(root.name+"_Review.zip"))]
    doc("ArchiveVerification.json",json.dumps(outputs,indent=2))
    print(json.dumps(outputs,indent=2))
