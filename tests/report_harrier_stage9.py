"""Compare Harrier Stage 9 calibration phases and verify their evidence ZIPs."""

import argparse
import json
from collections import Counter
from pathlib import Path
from statistics import mean, median, quantiles

from report_harrier_stage6 import archive, comparison, digest, rows, write_rows
from report_harrier_stage8 import frame_statistics


def read(path):
    return rows(path) if path.is_file() else []


def latest_result(root):
    result = {}
    for path in (root / "Status.txt", root / "RuntimeStatus.txt"):
        if path.is_file():
            for line in path.read_text(encoding="utf-8-sig").splitlines():
                if line.strip():
                    test, code = line.rsplit(maxsplit=1)
                    result[test] = code
    return result


def ground_summary(source):
    series = {}
    for r in source:
        series.setdefault((r["case"], r["mass_kg"], r["hz"]), []).append(r)
    for (case, mass, hz), records in series.items():
        tail = records[-30:]
        end = records[-1]
        yield dict(case=case, mass_kg=mass, hz=hz, contact_count=end["contacts"], terminal_alt_m=end["alt_m"],
                   terminal_pitch_deg=end["pitch_deg"], terminal_bank_deg=end["bank_deg"],
                   terminal_speed_mps=end["ground_mps"], terminal_vertical_mps=end["vertical_mps"],
                   mean_wheel_load_n=mean(float(r["total_wheel_n"]) for r in tail),
                   weight_n=end["weight_n"], peak_total_wheel_n=max(float(r["total_wheel_n"]) for r in records),
                   mean_vertical_residual_n=mean(float(r["vertical_force_n"]) for r in tail),
                   mean_pitch_nm=mean(float(r["pitch_nm"]) for r in tail),
                   mean_roll_nm=mean(float(r["roll_nm"]) for r in tail), guard=end["guard"])


def wheel_peaks(source):
    peaks = {}
    for r in source:
        key = r["case"], r["hz"]
        if key not in peaks or float(r["normal_n"]) > float(peaks[key]["normal_n"]):
            peaks[key] = r
    names = ("Nose", "Main", "Left outrigger", "Right outrigger")
    return [dict(r, assembly=names[int(r["wheel"])]) for r in peaks.values()]


def summary(records):
    return dict(Counter(r["status"] for r in records))


def stats(values):
    tail = quantiles(values, n=100, method="inclusive")
    return dict(median_us=median(values), p95_us=tail[94], p99_us=tail[98])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("stage8b", type=Path)
    parser.add_argument("--phase-a", action="store_true")
    parser.add_argument("--no-package", action="store_true")
    args = parser.parse_args()
    root, prior = (p.resolve(strict=True) for p in (args.root, args.stage8b))
    status = latest_result(root)

    def table(name, records):
        values = list(records)
        if values:
            write_rows(root / f"{name}.csv", values)
        return values

    def document(name, text):
        (root / f"{name}.md").write_text(text.strip()+"\n",encoding="utf-8")

    phases = ["PhaseABefore", "PhaseAAfter", "IntegratedOff", "IntegratedOn"]
    phase_csv = {name: root / name for name in phases if (root / name).is_dir()}
    if status.get("PhaseAFinal")== "0":
        phase_csv["PhaseAAfter"]=root/"PhaseAFinal"
    measurements = {name: read(folder / "HoverDynamicSummary.csv") for name, folder in phase_csv.items()}
    contact = {name: read(folder / "IndividualWheelLoads.csv") for name, folder in phase_csv.items()}
    steady = {name: read(folder / "GroundSettlingTests.csv") for name, folder in phase_csv.items()}
    picked = {name: wheel_peaks(rows_) for name, rows_ in contact.items()}
    peak_rows = table("WheelLoadSpikeAnalysis", (
        dict(row, phase=name) for name, records in picked.items() for row in records
    ))
    if not args.phase_a:
        table("RepresentativeWheelLoadTelemetry", (
            dict(row, phase=phase) for phase in ("PhaseABefore", "PhaseAAfter", "IntegratedOn")
            for row in contact.get(phase, ()) if row["hz"]=="60" and row["case"] in
            ("Land050", "BounceStress", "GroundInhibition", "LandOverride")
        ))
    table("LandingGearGeometry", (dict(r, phase=name) for name in ("PhaseABefore", "PhaseAAfter")
                                for r in read(root / name / "LandingGearGeometry.csv")))
    parking_runs = ("ParkingBeforeGibraltar", "ParkingBeforeHeathrow", "ParkingAfterGibraltar", "ParkingAfterHeathrow",
                    "ParkingFixedHeathrow",
                    "ParkingFinalGibraltar", "ParkingFinalHeathrow", "LandingRecheckGibraltar", "LandingRecheckHeathrow",
                    "LandingVerifiedGibraltar", "LandingVerifiedHeathrow")
    parking = table("ParkingPlacementTests", (dict(row, run=name) for name in parking_runs
                                             for row in read(root / name / "ParkingPlacementTests.csv")))
    settling = [dict(row, phase=name) for name, records in steady.items() for row in ground_summary(records)]
    table("StaticGroundEquilibrium", (r for r in settling if r["case"] in ("settling", "static engine-off", "sloping")))
    table("GroundSettlingTests", (r for r in settling if r["case"] in ("settling", "uneven contact", "sloping")))
    table("BrakingTests", (r for r in settling if r["case"] in ("braking", "steering and braking", "free rolling")))
    table("GroundHandlingTests", settling)
    table("VerticalUnloadingTests", (r for r in settling if r["case"]=="vertical unloading"))

    def reports(name):
        return [r for r in measurements.get(name, []) if r["version"]=="Stage7"]

    def pair_runs(before, after):
        indexed = {(r["case"],r["hz"]):r for r in reports(before)}
        for r in reports(after):
            key = r["case"],r["hz"]
            if key not in indexed:
                continue
            a = indexed[key]
            yield dict(case=key[0],hz=key[1]) | {
                f"{label}_{k}":row[k] for label,row in (("before",a),("after",r)) for k in row
                if k not in ("case","hz","version","trace")
            }

    phase_a = table("PhaseAComparison", pair_runs("PhaseABefore", "PhaseAAfter"))
    table("IntegratedValidationComparison", pair_runs("PhaseABefore", "IntegratedOn"))
    table("PhaseBComparison", pair_runs("IntegratedOff", "IntegratedOn"))
    table("TimestepConvergence", (r for r in phase_a if r["case"] in
                                ("Land050","BounceStress","GroundInhibition","CombinedDrift")))
    for name, cases in {
        "TouchdownResults":{"Land025","Land050","Land100","LandHeavy","LandLight","LandCrosswind","BounceStress","PartialContact"},
        "BounceTests":{"BounceStress","PartialContact","Land050"},
        "GroundInhibitionTests":{"GroundInhibition"},
        "ManualTakeoverTests":{"ManualThrottle","ManualNozzle","LandOverride","LandAbort","FocusLoss"},
        "WindDisturbanceTests":{"Crosswind","LandCrosswind","GustTurbulence","Headwind","Tailwind"},
        "NearSurfaceHoverTests":{"NearSurfaceHover","NearSurfaceCrosswind"},
    }.items():
        table(name,(dict(row,phase=phase) for phase in phases for row in reports(phase) if row["case"] in cases))
    table("VerticalLandingTests", (dict(row,phase=phase) for phase in phases for row in reports(phase)
                                  if row["case"].startswith("Land")))

    picked_60 = [r for r in peak_rows if r["hz"]=="60" and r["phase"] in ("PhaseABefore","PhaseAAfter")
                 and r["case"] in ("Land050","BounceStress","GroundInhibition")]
    root_causes = "\n".join(
        f"| {r['phase']} | {r['case']} | {r['assembly']} | {float(r['time_s']):.4f} | "
        f"{float(r['normal_n'])/1000:.3f} | {float(r['body_stop_n'])/1000:.3f} |"
        for r in picked_60
    )
    amplitude = "\n".join(
        f"| {r['case']} | {float(r['before_peak_wheel_load_n'])/1000:.2f} → "
        f"{float(r['after_peak_wheel_load_n'])/1000:.2f} | "
        f"{float(r['before_touchdown_vs_mps']):.3f} → {float(r['after_touchdown_vs_mps']):.3f} | "
        f"{r['before_bounces']} → {r['after_bounces']} | {r['after_end_contacts']} | {r['after_outcome']} |"
        for r in phase_a if r["hz"]=="60" and r["case"] in
        ("Land025","Land050","Land100","LandCrosswind","BounceStress","PartialContact","GroundInhibition")
    )
    parking_table = "\n".join(f"- {p['run']} at {p['airport']}. {p['status']}, visible {p['visible']}, "
                              f"{p['lat']} / {p['lng']}, altitude {p['alt_m']} m."
                              for p in parking)
    phase_a_finding = f"""
## Phase A findings

The legacy second hard-stop contribution applied a positive chassis force equivalent
to channel mass times inward contact velocity divided by the per-contact scheduler
step. This accounted for 568.9 kN of the 601.9 kN bounce peak and 1,072.0 kN of the
1,153.1 kN ground-inhibition peak. They were measured with the original scripts.
The revised wheel path uses terrain-relative velocity, a unilateral spring and
damper, and a continuously engaged progressive stop. Strut pose is limited to
authored travel. Additional deformation is a compliant stop displacement, without
an instantaneous chassis velocity correction or a force ceiling on Harrier wheels.

| Phase | Fixture | Wheel | Time (s) | Individual peak (kN) | Legacy chassis stop (kN) |
| --- | --- | --- | ---: | ---: | ---: |
{root_causes}

| 60 Hz fixture | Peak load before → after (kN) | First contact vertical speed (m/s) | Bounces before → after | Ending loaded wheels | Outcome |
| --- | ---: | ---: | ---: | ---: | --- |
{amplitude}

{parking_table}
"""
    document("WheelLoadFailureAnalysis", "# Wheel load investigation\n" + phase_a_finding)
    document("PhaseAValidation", "# Harrier contact and suspension\n" + phase_a_finding)
    if args.phase_a:
        return

    baseline_check = table("BaselineReproduction", (dict(row, run=stage) for stage, a, b in
        (("Stage7",prior/"Stage7After",root/"Stage7Before"),
         ("Stage2",prior/"Stage2After",root/"Stage2Before"),
         ("Stage8B",prior/"Revised",root/"Stage8BBefore"))
         for row in comparison(a,b)))
    report_regressions = {}
    references = [(f"Stage{i}{label}Regression", prior/f"Stage{i}After", root/f"Stage{i}After")
                  for i,label in enumerate(("Drag","Aerodynamic","Lateral","Nozzle","Reaction","Attitude"),1)]
    references.extend([
        ("Stage7HoverLandingRegression",root/"Stage7Before",root/"Stage7After"),
        ("Stage8ARegression",prior/"RevisedStage8A",root/"Stage8AAfter"),
        ("Stage8BRegression",prior/"Revised",root/"Stage8BAfter"),
        ("DisabledGroundEffectRegression",phase_csv.get("PhaseAAfter",root/"PhaseAAfter"),root/"IntegratedOff"),
        ("CrossAircraftRegression",prior/"Cross",root/"Cross"),
        ("DeterminismComparison",root/"IntegratedOn",root/"IntegratedRepeat"),
        ("FixedStateDeterminism",root/"PhaseBFinal",root/"PhaseBRepeat"),
        ("StockA380AileronRegression",root/"AdditionalCross/Before/a380-aileron-calibration",root/"Cross/a380-aileron-calibration"),
    ])
    for batch,name in (("ground-calibration","SharedGroundRegression"),("mass-properties-batch","MassPropertiesRegression"),
                       ("airbus-automatic-trim","AirbusAutomaticTrimRegression")):
        if status.get(f"{batch}-Before")==status.get(f"{batch}-After")=="0":
            references.append((name,root/"AdditionalCross/Before"/batch,root/"AdditionalCross/After"/batch))
    for name, a, b in references:
        if a.is_dir() and b.is_dir():
            shared=None
            if name=="DisabledGroundEffectRegression":
                shared={p.relative_to(a).as_posix() for p in a.rglob("*.csv")
                        if (b/p.relative_to(a)).is_file()}
            report_regressions[name]=summary(table(name,comparison(a,b,shared)))

    def result_docs(name):
        return read(root / name)

    phase_b = next((name for name in ("PhaseBFinal","PhaseBSweep") if (root/name/"SpringDamperTests.csv").is_file()),
                   "PhaseB")
    effect = result_docs(f"{phase_b}/GroundEffectClearanceSweep.csv")
    table("GroundEffectClearanceSweep",effect)
    effect_force = result_docs(f"{phase_b}/GroundEffectForceConsistency.csv")
    effect_moment = result_docs(f"{phase_b}/GroundEffectMomentConsistency.csv")
    effect_metrics = "The complete force and moment sweep is unavailable."
    if len(effect)==140 and effect_force and effect_moment:
        max_drag=max(float(r["drag_removed_left_n"])+float(r["drag_removed_right_n"]) for r in effect)
        residual_n=max(float(r["residual_n"]) for r in effect_force)
        residual_nm=max(float(r["residual_nm"]) for r in effect_moment)
        effect_metrics=(f"The sweep covered {len(effect)//2} matched conditions. Maximum induced drag removed was "
                        f"{max_drag:.1f} N. Force and moment closure residuals peaked at "
                        f"{residual_n:.2g} N and {residual_nm:.2g} N·m.")
    tab_files = {"ConventionalGroundEffect":"GroundEffectClearanceSweep", "PoweredGroundEffect":"PoweredGroundEffect",
                 "GroundEffectForceConsistency":"GroundEffectForceConsistency",
                 "GroundEffectMomentConsistency":"GroundEffectMomentConsistency",
                 "SurfaceHeightValidation":"SurfaceHeightValidation", "SpringDamperTests":"SpringDamperTests",
                 "BumpStopTests":"BumpStopTests","SuspensionCompressionTests":"SpringDamperTests",
                 "TyreForceTests":"TyreForceTests","MechanicalEnergyBalance":"MechanicalEnergyBalance"}
    for name, file in tab_files.items():
        table(name,result_docs(f"{phase_b}/{file}.csv"))
    table("ContactForceConsistency",result_docs(f"{phase_b}/ContactForceConsistency.csv"))
    table("ContactMomentConsistency",result_docs(f"{phase_b}/ContactMomentConsistency.csv"))
    table("NearSurfaceHoverTests",(dict(r,phase=phase) for phase in ("IntegratedOff","IntegratedOn")
                                   for r in read(root/phase/"NearSurfaceHoverTests.csv")))
    table("ReactionThrustBudget",(dict(phase=phase,case=r["case"],hz=r["hz"],
                                     minimum_main_n=r["minimum_main_n"],minimum_margin_n=r["minimum_margin_n"],
                                     peak_budget_residual_n=r["max_budget_residual_n"],outcome=r["outcome"])
                                  for phase in phases for r in reports(phase)))
    table("VerticalForceBalance", (dict(r,phase=phase) for phase in phases for r in reports(phase)
                                  if r["case"] in ("Land050","GroundInhibition","AltitudeInsufficient","NearSurfaceHover")))
    visual_runs = (*parking_runs,"VisualGibraltar","VisualHeathrow","ReplayBefore","ReplayAfter","LiveBefore","LiveAfter")
    visual=table("VisualVerification",(dict(r,run=run) for run in visual_runs
                                      for r in read(root/run/"VisualVerification.csv")))
    table("ReplayIsolationNumericalRegression",(r for r in visual if r["test"].startswith("replay_")))
    replay=table("ReplayCompatibility",(dict(r,run=run) for run in visual_runs
                                        for r in read(root/run/"ReplayCompatibility.csv")))
    timing=read(root/phase_b/"PerformanceSamples.csv")
    perf_text="Contact microbench timings are unavailable."
    if timing:
        performance=table("PerformanceComparison",(
            dict(mode=mode,metric=k,**stats([float(r[k]) for r in timing if r["mode"]==mode]))
            for mode in sorted({r["mode"] for r in timing}) for k in timing[0] if k.endswith("_us")
        ))
        perf_text="\n".join(f"- {r['mode']}, {r['metric']}. Median {r['median_us']:.2f} µs, "
                            f"p95 {r['p95_us']:.2f} µs, p99 {r['p99_us']:.2f} µs."
                            for r in performance if r["metric"] in ("contact_us","physics_us","tunnel_us"))
    frame_perf=table("FramePerformanceComparison",(dict(run=run,capture=p.stem,**frame_statistics(p))
                     for run in ("ReplayBefore","ReplayAfter","LiveBefore","LiveAfter")
                     for p in sorted((root/run).glob("Harrier_*Performance_*.csv"))))
    frame_texts=[]
    for run in ("ReplayBefore","ReplayAfter","LiveBefore","LiveAfter"):
        for camera in sorted({r["camera"] for r in frame_perf if r["run"]==run and "camera" in r}):
            values=[r for r in frame_perf if r["run"]==run and r.get("camera")==camera and "fps" in r]
            if values:
                frame_texts.append(f"- {run}, {camera}. {len(values)} captures, median {median(r['fps'] for r in values):.2f} FPS, "
                                   f"median capture p95 {median(r['p95_frame_ms'] for r in values):.2f} ms.")
    frame_text="\n".join(frame_texts) or "Matched onscreen benchmark results are unavailable."
    hover_fps=[]
    for run in ("LiveBefore","LiveAfter"):
        for enabled in (0,1):
            matches=[r for r in frame_perf if r["run"]==run and "fps" in r and
                     int(r["capture"].rsplit("_",1)[1])%2==enabled]
            if matches:
                hover_fps.append(f"- {run}, assistance {'on' if enabled else 'off'}. "
                                 f"Median {median(r['fps'] for r in matches):.2f} FPS over {len(matches)} captures.")
    if hover_fps:
        frame_text+="\n"+"\n".join(hover_fps)
    landing_texts=[]
    for run in parking_runs:
        trace=read(root/run/"LiveLandingTelemetry.csv")
        if trace:
            latch=next((r for r in trace if r["status"]=="9"),None)
            states=", ".join(sorted({r["status"] for r in trace}))
            end=trace[-1]
            landing_texts.append(f"- {run}. Observed status IDs {states}, {end['contacts']} ending contacts, "
                                 f"touchdown latch {'observed' if latch else 'absent'}."+
                                 (f" First latch sample at {float(latch['wall_ms'])/1000:.2f} s wall time, "
                                  f"vertical speed {float(latch['vertical_mps']):.2f} m/s." if latch else ""))
    landing_text="\n".join(landing_texts)
    prior_stage7=read(root/"Stage7Before/HoverDynamicSummary.csv")
    revised_stage7=read(root/"Stage7After/HoverDynamicSummary.csv")
    revised_cases={(r["case"],r["version"],r["hz"]):r for r in revised_stage7}
    stage7_metrics=table("Stage7CaseRegression",(
        dict(case=r["case"],version=r["version"],hz=r["hz"],distinct_fields=" ".join(k for k,v in r.items() if v!=after[k]))
        for r in prior_stage7 if (after:=revised_cases.get((r["case"],r["version"],r["hz"]))) is not None
    ))
    videos=read(root/"VideoVerification.csv")
    table("TestManifest",(
        [dict(test=k,status=v,source="process exit code") for k,v in status.items()] +
        [dict(test=r["test"],status=r["result"],source=r["run"]) for r in visual] +
        [dict(test=r["case"],status=r["outcome"],source=phase,hz=r["hz"],trace=r["trace"])
         for phase in phases for r in reports(phase)]
    ))

    summary_text=f"""
The accepted baseline measured {sum(r['status']=='Identical' for r in baseline_check)} identical
numerical CSVs. The large legacy peaks were caused by the chassis bottom-out impulse.
Harrier now uses the shared terrain-relative tyre solver and a progressive unilateral
suspension stop. The archived high-clearance hover and the ground-contact findings are
reported separately. Desktop simulator behaviour does not establish real Harrier performance.
"""
    document("ExecutiveSummary","# Harrier Stage 9\n"+summary_text)
    document("BaselineReproduction","# Accepted Stage 8B reproduction\n"+summary_text)
    document("LandingGearGeometryAudit","""
# Geometry audit

The aircraft has a nose gear, a main fuselage gear, and independent left and right
outriggers. LandingGearGeometry.csv records the authored attachment and unloaded
patch, steering and radius inputs, strut axis, stroke, design mass, rate and damping.
Coordinates are model-space +X right, +Y up and −Z forward. A physical contact patch
is an offset along suspension travel. The visual wheel centre and its rotational
pivot are separate model references. The existing recorder still records suspension
position, wheel rotation and steering angle.
""")
    document("SuspensionCalibration","""
# Suspension calibration

Harrier retains the authored spring rates, strut travel, suspension axes and damping.
A quadratic stop term begins at 80% stroke. It stores energy as travel increases
and has zero contribution and slope at entry. Patch movement stops at authored
travel. Beyond it, the model treats extra compression as stop compliance. The Harrier
uses no peak-load ceiling. The original wheel-group masses were unsprung lumped
values. The provisional rotating inertia uses a solid disc with one quarter of
that mass. Rolling resistance uses the shared aircraft model. Legacy friction
coefficients are retained and brake torque remains bounded by the shared tyre
contact solver. Aircraft mass properties and the other aircraft contact profiles
are unchanged.
""")
    document("GroundContactImplementation","""
# Ground contact

Terrain-relative patch velocity includes the angular contribution at the contact
point. Normal response is unilateral. Tyre forces use the resolved normal and
ground-relative slip. The existing parked brake and pedal/keyboard commands now
drive physical torque through the shared aircraft tyre model. The static fitter
allows a lightly loaded or unloaded corner and requires useful support at three
or more stations. Real contact continues to drive the Stage 7 touchdown latch.
""")
    document("ParkingPlacementAudit","# Airport parking\n\n"+parking_table+"""

Heathrow's circular runway used a circumscribed parking exclusion that reached
past its rectangular mesh bounds. The Harrier check now rejects this false positive
using the runway's authored bounds in its own horizontal frame. The original stand
and the other aircraft assignments are retained. The carrier deck was not validated.
""")
    document("GroundEffectModel",f"""
# Provisional ground effect

The optional wing correction reduces existing induced drag on the two Harrier
wing assemblies only. It samples the actual terrain relative to a representative
wing point on each side. General span-scaled drag-reduction examples bound the
shape. The implementation does not add wing lift, modify tail downwash, or alter
engine output. The feature is off by default. {len(effect)} fixed-state samples
were exported by the Phase B sweep.

Powered jet–ground force is withheld. The cited studies show competing fountain,
suckdown and ingestion effects. The simulator does not have the configuration-
specific pressure or engine-inlet data needed to separate them.
""")
    document("GroundEffectLimitations","""
# Ground-effect limitations

The correction is an engineering estimate for attached conventional wing flow.
It does not model jet fountain, unsteady ground vortices, ingestion or surface
heating. The powered force CSV exposes actual nozzle state and vertical propulsion
with zero additional jet–ground correction. Surfaces rejected by the ground-effect
query do not generate forces. Carrier-deck and water interaction are outside the
validated envelope.
""")
    document("SurfaceHeightValidation","""
# Surface height

The model uses the terrain height and normal at each representative wing point.
It removes the existing HeightData reporting bias, excludes invalid or unsupported
surfaces and fades smoothly to the free-air model. The surface sweep includes
horizontal, sloping and rejected cases where exercised by the deterministic fixture.
""")
    document("ControllerIntegration","""
# Controller integration

Ground state comes from loaded wheel contact. Stage 7 hover and its touchdown
latch keep the same controller logic. The optional wing-force adjustment flows
through the existing force accumulation, so controller force balance sees the
same physical wrench as the integrator. Stage 5 remains the default.
""")
    document("AcceptanceCriteria","""
# Simulator acceptance criteria

Use the existing flight-case outcomes and flight guards without modification.
Assess wheel-load reduction, contact stability and touchdown latching separately.
A stress case can improve materially and still be unsuitable for a nominal
landing. Compare 30, 60, 120 and 240 Hz at matched durations and input commands.
Static support requires at least three loaded stations and checks force and
moment closure. The force fixture tests isolate the actual production contact
wrench and the wing correction. Their maximum permitted residuals are 10⁻⁷ N or
N·m for contact and 10⁻⁵ N or N·m for ground effect. Disabled ground effect must
preserve common Phase A results. Compare deterministic repeats by SHA-256 with
wall-clock samples excluded. Manual simulator evaluation remains a separate step.
""")
    document("PhaseOrdering","""
# Validation order

Phase A reproduced the legacy wheel loads, corrected the Harrier stop and parking
fit, and checked the revised contact model before adding near-ground aerodynamics.
Phase B evaluated an optional wing induced-drag correction in isolated conditions.
Phase C repeated both optional settings through landing, unloading, wind and hover
cases. The archive retains preliminary failed test attempts beside the final runs.
""")
    document("ControllerLimitations","""
# Remaining limitations

The Stage 3 approach limitation and airborne transition guard findings are open.
Wheel coefficients and compliant stop are simulator estimates. Aerodynamic ground
effect is optional and powered near-ground interaction is uncalibrated. The manual
flight observations can be scoped around the established reference conditions,
with human workload, physical flight controls and transition handling still open.
""")
    document("ReferenceSources","""
# Reference sources

- General conventional ground-effect drag reductions at fixed lift. [FAA Pilot’s Handbook, chapter 5](https://www.faa.gov/sites/faa.gov/files/pilots/pilot_handbook.pdf#page=110)
- Wing geometry and high-lift sensitivity. [NACA wind tunnel investigation](https://ntrs.nasa.gov/citations/19930081443)
- Competing powered-lift mechanisms. [NASA V/STOL ground-effects survey](https://ntrs.nasa.gov/citations/19860003831)
- Configuration-specific model and near-ground uncertainty. [NASA YAV-8B computations](https://ntrs.nasa.gov/citations/20020057967)
- FlightSimulator accepted Stage 7, Stage 8A and Stage 8B baseline archives.
""")
    document("DataDictionary","""
# Data dictionary

Coordinates are metres in model/body axes unless stated otherwise. Forces use N,
moments N·m, pressure Pa, speed m/s, and time seconds. Wheel indices 0/1/2/3 are
nose/main/left outrigger/right outrigger. Legacy contact step is the scheduler step,
not the outer trajectory cadence. The calibrated stop force is the compliant
elastic increment. The old split records a travel-limit term and a separate chassis
bottom-out impulse expressed as force. Historical replays contain wheel pose but
not a measured history of contact or near-ground aerodynamic forces.
""")
    hashes="\n".join(f"- {name}. {values}" for name,values in report_regressions.items())
    ctest=root/("CTestFinal.log" if (root/"CTestFinal.log").is_file() else "CTest.log")
    ctest_result=next((line.strip() for line in ctest.read_text(encoding="utf-8-sig",errors="replace").replace("\0","").splitlines()
                       if "tests passed" in line),"See CTest.log") if ctest.is_file() else "CTest result pending"
    document("EngineeringReport",f"""
# Harrier Stage 9 ground and landing calibration

{summary_text}

{phase_a_finding}

## Ground effect and integrated validation

The optional conventional correction acts only on Harrier wing induced drag.
Powered jet–ground force was deferred because the available sources do not
justify a quantitative force law for this simulator. The model is disabled by
default. The fixed-state sweeps, near-surface hover and selected traffic states
are separate from the Phase A suspension comparison.

{effect_metrics} The frozen force sweep uses a dedicated aerodynamic datum
independent of wheel and airframe contact. Early fixture attempts used the same
low sloping datum for contact at zero elapsed time, so the legacy scrape impulse
could produce a non-finite wrench. The failed attempts are retained. Integrated
testing keeps the contact model engaged.

At 60 Hz, the 4 m calm hover completed in both settings with the same 0.3272 m
peak altitude error and 0.2666 m drift to shown precision. The same fixture with
crosswind is included. These checks do not quantify powered ground effect. The
accepted 300 m, 120 s hover held 0.2666 m final drift, 0.0597 m maximum height
error and 0.4157° peak attitude error. The 8,800 kg climb/hold deficit at 3,000 m
remains a limited-thrust case.

## Regression and desktop evidence

RelWithDebInfo. {ctest_result}.

{hashes}

The disabled ground-effect comparison uses common Phase A and integrated cases.
New near-surface fixtures have separate output. Landing and stress trajectories
are expected to change where the revised contact law engaged. Stage 7 trace files
include the revised unloaded-patch clearance even when airborne. At the case-summary
level, {sum(not row['distinct_fields'] for row in stage7_metrics)} of {len(stage7_metrics)}
matched Stage 7 records were exactly equal. The 60 Hz manual landing override case
still transferred throttle to the pilot and finished with four contacts. Its final
displacement increased from 16.19 m to 48.40 m with the revised contact model.
The stress bounce increased from one rebound to two at 60 Hz. Those are material
ground-handling differences to include in manual simulator evaluation.

Desktop check results were {dict(Counter(r['result'] for r in visual))}.
Observed native replay versions were {sorted({r['version'] for r in replay})}.
Decoded video results were {dict(Counter(r['result'] for r in videos))}.
The runtime scenarios checked park fit, selection, F5, occupancy rejection, ground
loads, the F11 switch, nozzle and assistance input, forced LODs 0–5, both camera
views, forward/backward replay seeking and replay controller isolation. Live tyre
braking load was checked by the deterministic fixtures. A manual ground-driving
and suspension-animation inspection remains open. Recorded wheel poses continue
to replay. Historical contact loads and ground-effect forces are unavailable.
The tests used scripted input and did not include human piloting or a physical joystick.
Heathrow airborne fixtures are distinguished from normal shared parking checks.
The initially missed touchdown latch was traced to the scripted pilot being armed
before the camera refresh. Refresh correctly releases relative mouse capture.
The recheck moved pilot arming after the refresh. Status IDs 1, 7 and 9 denote
waiting for pilot input, active assistance and latched touchdown respectively.

{landing_text}

PerformanceComparison.csv separates isolated ground calculations, terrain queries
and physics steps when measured. FramePerformanceComparison.csv contains the
matched onscreen capture summary when run.

{perf_text}

{frame_text}

The microbench uses an isolated terrain fixture to separate contact, terrain,
physics and snapshot costs. The delta between calibrated on and off includes
the wing terrain samples and correction. It is not a production terrain query
latency measurement. Short sequential desktop captures indicate workload range;
uncontrolled desktop load makes them unsuitable for claiming a rendering speedup.
No matched live ground FPS measurement was obtained.

## Scope and remaining work

The recorded Harrier landing gear geometry, wheel radii, strut axes and mass
properties were preserved. The wheel normal-force law, braking coupling and parking fit are
Harrier scoped. Existing airborne control gains and propulsion ratings are retained.
Initial manual simulator flight evaluation can use the tested conditions only
where the contact and mode tests pass. Full Harrier transition and powered
near-ground flight validation remain outside that conclusion.

## Source files

- AircraftWheelContact.h, AircraftWheelStaticSupport.h, SpringModel.h and SpringModel.cpp
  implement and expose the Harrier's progressive stop and equilibrium response.
- HarrierRigidBody.cpp and HarrierRigidBody.h configure the Harrier wheels, route braking,
  expose terrain-relative hover and contact readings, and register the optional wing sampler.
- WorldSystem.cpp and WorldSystem.h implement the Harrier parking fit, narrow the circular-runway
  occupancy check, report the blocker, and supply the terrain-only query for the wing sampler.
- AerodynamicDiagnosticsWindow.cpp/.h display live Harrier wheel, ground and effect diagnostics.
- HarrierGroundEffect.h defines the bounded span-scaled induced drag correction.
- AeroForceGenerator.cpp and AeroForceGenerator.h implement the optional sampler and per-wing
  force and moment accounting. AeroSectionSubElementForceGenerator.cpp applies it once to induced drag.
- FlightCalibration.cpp, FlightCalibration.h and QtMain.cpp expose the Stage 9 batch and focused probes.
  CMakeLists.txt registers the two new CTest targets.
- tests/HarrierStage1Calibration.inl separates the diagnostic plane from physical contact during a
  frozen sweep. tests/HarrierStage7Calibration.inl retains the accepted fixtures and adds optional
  legacy wheel instrumentation and a near-surface guard for the new fixture.
- tests/HarrierStage9Calibration.inl exercises ground contact, fixed-wrench reconciliation, deterministic
  landing and hover, sensitivity to timestep and isolated workload timings.
- tests/RuntimeFlowSmoke.h exercises desktop parking, occupancy, control handover and landing replay.
- tests/report_harrier_stage9.py generates the comparison tables, manifests, reports and verified archives.
""")
    if args.no_package:
        return

    metadata={"FullManifest.json","ReviewManifest.json","ArchiveVerification.json","OriginalLastpos.json"}
    local={p for p in root.rglob("*") if p.is_file() and p.name not in metadata}
    bulky={p for p in local if {"Cross","AdditionalCross"}.intersection(p.relative_to(root).parts) and
           ("Telemetry" in p.relative_to(root).parts or p.suffix.lower() in (".bin",".mp4"))}
    if bulky:
        table("LocalCrossAircraftEvidence",(dict(file=p.relative_to(root).as_posix(),bytes=p.stat().st_size,sha256=digest(p))
              for p in sorted(bulky)))
        local.add(root/"LocalCrossAircraftEvidence.csv")
    document("ArchiveScope",f"""
The Full ZIP includes Stage 9 raw data, original excessive-load traces, both
validation phases, integrated output, repeat measurements and runtime evidence.
{len(bulky)} recalculated cross-aircraft raw files remain local, with hashes and
archived comparison data. The Review ZIP omits duplicate or off-cadence telemetry
and large video files as recorded in its manifest.
""")
    full=(local-bulky)|{root/"ArchiveScope.md"}
    excluded={"Cross","AdditionalCross","IntegratedRepeat","PhaseAAfter","Stage7Before","Stage2Before","Stage8BBefore","Stage1After","Stage2After",
              "Stage3After","Stage4After","Stage5After","Stage6After","Stage7After","Stage8AAfter","Stage8BAfter"}
    def review_file(p):
        parts=p.relative_to(root).parts
        if excluded.intersection(parts) or p.suffix.lower()==".mp4":
            return False
        if len(parts)>1 and p.name in ("IndividualWheelLoads.csv", "GroundSettlingTests.csv"):
            return False
        if p.suffix.lower()==".bin" and parts[0].startswith(("ParkingFinal", "LandingRecheck")):
            return False
        if "Telemetry" in parts and not p.stem.endswith("_60"):
            return False
        if p.suffix.lower()==".png" and p.stem.endswith(("_LOD1", "_LOD2", "_LOD3", "_LOD4")):
            return False
        return True

    review={p for p in full if review_file(p)}
    results=[
        archive(root,root.with_suffix(".zip"),full,full,"FullManifest.json"),
        archive(root,root.with_name(root.name+"_Review.zip"),review,full,"ReviewManifest.json"),
    ]
    for result in results:
        result["archive_sha256"]=digest(Path(result["path"]))
    (root/"ArchiveVerification.json").write_text(json.dumps(results,indent=2),encoding="utf-8")
    print(json.dumps(results,indent=2))


if __name__=="__main__":
    main()
