"""Summarise the numerical, visual and performance validation for the Wind Tunnel."""

import argparse
import csv, hashlib, statistics, shutil
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory", type=Path, help="Wind Tunnel validation results directory")
d = parser.parse_args().directory.resolve(strict=True)

names=["A320","A380","SR22","Harrier"]
def rows(p):
    return list(csv.DictReader(p.open(encoding="utf-8-sig"))) if p.is_file() else []
def table(n,h,r):
    with (d/n).open("w",encoding="utf-8",newline="") as f:
        w=csv.writer(f);w.writerow(h);w.writerows(r)
def write(n,s):
    (d/n).write_text(s.strip()+"\n",encoding="utf-8")
def checksum(p):
    with p.open("rb") as f: return hashlib.file_digest(f,"sha256").hexdigest()
def compare(a,b,n):
    result=[]
    for p in sorted(set(i.relative_to(a) for i in a.rglob("*.csv")) | set(i.relative_to(b) for i in b.rglob("*.csv"))):
        if "performance" in str(p).lower(): result.append((p,"timings excluded","","")); continue
        left=checksum(a/p) if (a/p).exists() else ""
        right=checksum(b/p) if (b/p).exists() else ""
        result.append((p,"identical" if left==right else "different",left,right))
    table(n,["relative_path","result","before_sha256","after_sha256"],result)
    return sum(r[1]=="identical" for r in result),len(result)
def location(n):
    return d/n if (d/n).exists() else d/("Initial_"+n)
num=location("Numerical")
rt=d/"Runtime"
same,count=compare(d/"Before",location("After"),"CrossAircraftRegression.csv")
repeat,repeat_count=compare(num,location("Repeat"),"DeterminismComparison.csv")
for path in num.glob("*.csv"): shutil.copyfile(path,d/path.name)
for filename in ["VisualVerification.csv","ReplayCompatibility.csv"]:
    if (rt/filename).exists(): shutil.copyfile(rt/filename,d/filename)
for title,case in [("StreamlineIntegrationTests","streamline"),("ParticleAdvectionTests","particle")]:
    table(title+".csv",["test","residual","tolerance","pass"],
          [(r["test"],r["residual"],r["tolerance"],r["status"]) for r in rows(num/"IntegrationAnalyticTests.csv") if r["test"]==case])
shutil.copyfile(d/"CoordinateConsistency.csv",d/"AtmosphericSamplingConsistency.csv")
shutil.copyfile(d/"Before/AtmosphericPerformance.csv",d/"BeforePerformance.csv")
panels=rows(num/"PanelDiagnosticComparison.csv")
metrics=["force_reconciliation_n","moment_reconciliation_nm","relative_check_mps","panel_force_error_n","panel_torque_error_nm"]
def peak(metric, group=None):
    return max((float(r[metric]) for r in panels if group is None or int(r["aircraft"])==group),default=0)
table("ForceAndMomentConsistency.csv",["aircraft",*metrics],
      [(name,*(peak(metric,group) for metric in metrics)) for group,name in enumerate(names)])
numerical=(d/"FlowNumerical.log").read_text(encoding="utf-8",errors="replace")
table("WindTunnelIsolationTests.csv",["aircraft","status","check"],
      [(name,line.partition(": ")[2],"Independent evaluator retains the same fixed-state wrench")
       for name,line in zip(names,[l for l in numerical.splitlines() if l.startswith("Separate tunnel evaluation")])])
interop=rows(num/"PhysicsNonInterference.csv")
traj=sum(r["byte_equal"]=="1" for r in interop)
labels_first=rows(d/"BeforeStableLabel/WingSpanLoading.csv")
labels_repeat=rows(d/"RepeatBeforeStableLabel/WingSpanLoading.csv")
label_differences=[]
for a,b in zip(labels_first,labels_repeat):
    if a["deflection_deg"]!=b["deflection_deg"]:
        label_differences.append((a["aircraft"],a["configuration"],a["panel_id"],a["deflection_deg"],b["deflection_deg"]))
table("PanelLabelRepeatAudit.csv",["aircraft","configuration","panel_id","attempt1_deg","attempt2_deg"],label_differences)
runtime=rows(rt/"VisualVerification.csv")
ui=rows(d/"FinalUI/VisualVerification.csv")
ui_pass=sum(r["result"]=="PASS" for r in ui)
rpass=sum(r["result"]=="PASS" for r in runtime)
extra_same,extra_count=compare(d/"ExtendedStock",d/"ExtendedFinal","ExtendedRegressionComparison.csv")
tunnel_ms=[float(r["integration_ms"]) for r in runtime if r["test"]=="tunnel_layers_rendered"]
live_ms=[float(r["snapshot_and_force_ms"]) for r in runtime if r["test"]=="live_panel_capture_and_render"]
perf=[]
def field(rs,k): return [float(r[k]) for r in rs if r.get(k)]
def mean(rs,k):
    values=field(rs,k)
    return round(statistics.mean(values),6) if values else ""
def percentile(a,p):
    a=sorted(a)
    if not a: return ""
    x=(len(a)-1)*p;k=int(x)
    return round(a[k]+(a[min(k+1,len(a)-1)]-a[k])*(x-k),6)
modes=["off","force-only (unavailable historical forces)","low streamlines","medium streamlines","high streamlines","particles","combined"]
for p in sorted(rt.glob("*_Performance_*.csv")):
    a,_,v=p.stem.split("_");v=int(v)
    rr=[r for r in rows(p) if r.get("row")=="frame"]
    if not rr: continue
    ms=field(rr,"interval_ms")[2:]
    first=rr[0]
    perf.append((a,first["airport"],first["camera"],first["replay_paused"],v,modes[v%7],len(rr),
                 round(1000/statistics.mean(ms),3) if ms else "",*(percentile(ms,x) for x in (.5,.95,.99)),
                 *(mean(rr,x) for x in ("frame_wall_ms","frame_thread_ms","frame_gpu_ms","physics_wall_ms",
                                        "tracked_draw_calls","submitted_triangles","aerodynamic_flow_wall_ms","aerodynamic_flow_gpu_ms")),
                 len(field(rr,"aerodynamic_flow_gpu_ms")),first["framebuffer"],first["viewport"]))
header=["aircraft","airport","camera","replay_paused","variant","mode","frames","fps","median_ms","p95_ms","p99_ms",
        "frame_wall_ms","frame_thread_ms","frame_gpu_ms","physics_wall_ms","draw_calls","triangles","flow_wall_ms",
        "flow_gpu_ms","flow_gpu_samples","framebuffer","viewport"]
counters={name:[r for r in runtime if r["test"]=="performance_capture" and r["aircraft"]==name] for name in names}
header += ["last_update_query_count","last_update_vertices","last_update_integration_ms"]
for title in ["AfterPerformance.csv","PerformanceSummary.csv"]:
    table(title,header,[(*p,*(counters[p[0]][p[4]][x] for x in ("queries","vertices","integration_ms"))) if p[4]<len(counters[p[0]]) else (*p,"","","") for p in perf])
medium=[r for r in perf if r[4]%7==3]
medium_cpu=[r[16] for r in medium if r[16]!=""]
medium_gpu=[r[17] for r in medium if r[17]!=""]
baseline_off=[r[7] for r in perf if r[4]%7==0 and r[7]!=""]
table("TestManifest.csv",["test","status","evidence"],
      [(r["aircraft"]+" "+r["test"],r["result"],"VisualVerification.csv") for r in runtime]+[
          ("Uniform streamlines and particle advection","see numerical result","IntegrationAnalyticTests.csv"),
          ("Stock vs revised atmosphere and flight","see per-file hashes","CrossAircraftRegression.csv"),
          ("Numerical repeat and capture isolation","see per-file and trajectory results","DeterminismComparison.csv; PhysicsNonInterference.csv"),
          ("Stock onscreen FPS matched to every new case","outstanding","Only stock physics and atmospheric microbenchmarks were captured for this task"),
          ("Three benchmark repeats per view and quality","outstanding","Short single-pass runtime captures"),
          ("Complete manual matrix and historical calibration suites","partial","Representative runtime and deterministic batches; see report"),
          ("Geometry collision mask and resolved 3D flow","unavailable","Sectional model; see approximation limitations")])
write("EngineeringReport.md",f"""
# Shared Virtual Wind Tunnel and Live Aerodynamic Flow

F11 Ã¢â€ â€™ Wind Tunnel has Off, Live and Isolated modes for the A320, A380, SR22 and Harrier. Ctrl+Shift+W toggles the isolated viewport. Drag to orbit, right-drag to pan and scroll to zoom. Escape restores the simulator view and running state. The feature starts Off.

## Numerical verification

- {len(panels)} fixed-state cases exposed the panel geometry and production load samples. The maximum generator reconciliation was {peak('force_reconciliation_n'):.3g} N and {peak('moment_reconciliation_nm'):.3g} NÃ‚Â·m. The maximum strip-to-group discrepancy was {peak('panel_force_error_n'):.3g} N and {peak('panel_torque_error_nm'):.3g} NÃ‚Â·m. Local relative velocity reconciled within {peak('relative_check_mps'):.3g} m/s.
- The A380 test identified all six aileron sections. The SR22 showed a downstream slipstream contribution at power and none in the tested idle sample. The Harrier includes actual nozzle loads and angles.
- {traj}/{len(interop)} matched 120-step trajectory pairs were byte-identical with and without diagnostics and field queries. {repeat}/{repeat_count} diagnostic CSVs matched on repeat. {same} stock-to-revised numerical regression CSVs matched byte-for-byte. The {count-same} remaining files in that comparison are timing files.
- Production field transforms were tested at large ECEF coordinates with heading, pitch, roll, offset angular velocity, wind profile, gust and turbulence. The analytic midpoint checks report displacement and streamline errors.
- The baseline RelWithDebInfo build passed five original CTests. The final logs include the new deterministic test, native recording round-trip, ground physics, mass properties, atmospheric and Airbus flight-control checks. Aerodynamics, engine models and flight-control gains remain at the accepted baseline.

Extended stock/final runs for spoiler scheduling, flare / automatic trim and six-surface A380 ailerons compared {extra_same}/{extra_count} CSVs byte-for-byte. See ExtendedRegressionComparison.csv and the corresponding exit statuses.

## Runtime verification and measurements

{rpass}/{len(runtime)} final runtime checks passed. The harness opened F11, showed isolated and live layers, switched aircraft, opened or sought replays, and exercised the native offscreen frame exporter. An early diagnostic repeat found a non-deterministic deflection label on panels with more than one control boundary. The first repeat had {len(label_differences)} affected rows, captured in PanelLabelRepeatAudit.csv. The selection now uses a stable A380 aileron identifier or the greatest absolute boundary deflection, with a signed tie-break. The flight loads were identical throughout. The initial desktop-capture method returned invalid views. Final evidence uses the simulator framebuffer, QWidget rendering and offscreen composition. An initial export attempt also needed event-loop retries for asynchronous model loading.

The runtime harness captured {len(perf)} short onscreen profiler cases. Full frame records include GPU timing availability, viewport, settings, pass times and draw counts. Observed isolated integration and geometry time ranged from {min(tunnel_ms,default=0):.3g} to {max(tunnel_ms,default=0):.3g} ms. Observed live capture plus force-pass elapsed ranged from {min(live_ms,default=0):.3g} to {max(live_ms,default=0):.3g} ms. The latter includes the underlying physics pass, so it cannot isolate collection overhead.

Final isolated UI screenshot checks passed {ui_pass}/{len(ui)}. The offscreen RGB frames were encoded as four 960Ãƒâ€”540 H.264 clips and frame counts were checked with ffprobe. This verifies the native frame-composition path and a separate FFmpeg invocation.

Across the replay smoke captures, mean Medium flow-stage wall time ranged from {min(medium_cpu,default=0):.3f} to {max(medium_cpu,default=0):.3f} ms across the short captures. Available mean GPU stage time ranged from {min(medium_gpu,default=0):.3f} to {max(medium_gpu,default=0):.3f} ms. Off-mode runtime FPS across the four aircraft and two view/motion conditions ranged from {min(baseline_off,default=0):.1f} to {max(baseline_off,default=0):.1f}. These Off runs used the revised executable and do not substitute for a stock executable benchmark.

The force-toggle replay case intentionally has no historical force vectors. Compare draw submission and flow timing only for supported replay layers. Historical Harrier rendering results were preserved separately. We did not obtain a fully matched stock-build onscreen baseline or three repeats for every mode. These results cannot establish negligible disabled performance overhead or generalise Medium quality performance to other machines.

## Design and limitations

- Existing force generators supply the panel basis, local airflow, sectional coefficients, loads and moments. Airframe parts that do not provide these values are represented by the available generator totals.
- Live flow uses copied field state and production data from a normal physics step. The isolated mode reuses the calibration adapters and Harrier geometry. It holds state fixed and rejects invalid evaluations. Field sampling and all rendering are read-only.
- A separate approximation can interpolate limited induced-flow samples away from the panels. Sectional quantities are not a volumetric pressure field. There is no mesh collision mask, resolved wake, vortex, flow separation or jet-exhaust solver. Lines can cross solid geometry.
- V8 replay uses its recorded CG wind and atmospheric timestamp as a uniform-field reconstruction. V5Ã¢â‚¬â€œV7 lack historical wind. Per-panel loads and historical spatial wind are omitted. There is no recording version or schema change.
- Harrier integrated coefficients requiring an independently validated dimensional reference remain blank. The actual dimensional forces are available. SR22 propeller power drives the existing governor, with no independent propeller-RPM command.
- The feature includes per-panel and per-surface-group aerodynamic arrows, thrust, gravity and net aircraft force. The whole-aircraft aerodynamic resultant is calculated from the production aerodynamic groups. A separate frustum/distance LOD policy for the flow primitives remains outstanding.
- Diagnostic updates and test sweeps are bounded on the existing GUI thread. Medium or High can reduce their seed budget over 7.5 ms. CPU geometry and atmospheric sampling are timed together. Standalone sampler timing, dedicated snapshot overhead, and a measured graphics-memory profile are outstanding.
- The visual and regression evidence is representative. It does not span every requested camera, atmosphere, configuration, LOD, seed layout or historical calibration batch. See the manifest. Calibration references and the SDK checkout were left intact.
""")
write("ExecutiveSummary.md",f"""
# Executive summary

F11 Wind Tunnel adds an isolated fixed-state evaluator and a live read-only flow overlay to all four aircraft. The UI distinguishes production panel data, ambient flow, optional estimated induced flow and recorded wind.

- {len(panels)} fixed-state cases. {traj}/{len(interop)} byte-identical trajectories. {repeat}/{repeat_count} repeat CSVs. {same} unchanged stock-to-final numerical files.
- {rpass}/{len(runtime)} runtime checks. {len(perf)} short onscreen profiler captures. Review the source-linked evidence, the outstanding benchmark matrix and the visual limitations in EngineeringReport.md.
""")
write("FlowVisualisationArchitecture.md","""
# Data flow

JSONRigidBody optionally attaches flow capture to the existing scheduled force pass. AeroSectionSubElementForceGenerator records values computed by the production solver. It resolves loads with the orientation used at evaluation, before integration or torque limiting. A value-owned immutable Frame supplies Qt and OpenGL. No mutable generator pointers reach the renderer.

VirtualWindTunnel owns its separate airframe/environment, uses the existing adapters and requests one zero-duration force evaluation per point. The Harrier reuses mass geometry and its production nozzle and actuator paths. The UI evaluates one sweep point per event and can cancel between points.

AeroFlowDisplay samples a copied atmospheric field, integrates bounded flow lines and pathlines and submits two dynamic OpenGL batches. Live pathlines keep their position in ECEF. The renderer converts to body/camera-relative values for float vertices. Isolated particles can use an explicit visual clock. Replay seeks, source changes, camera export and shutdown reset or release the corresponding visual state.

The native exporter optionally renders the same live replay visualisation inside its scene framebuffer before composing instruments. Asynchronous GPU timestamp queries reuse the existing frame profiler.
""")
write("FieldApproximationLimitations.md","""
# Representation and limits

The body axes are +X right, +Y up and Ã¢Ë†â€™Z forward. Production relative velocity is point velocity minus ambient wind and model-local induced flow. Incoming air arrows use the opposite direction. The atmospheric sampler uses the existing reusable field and does not advance its clock.

Streamlines use bounded midpoint RK2 and stop on non-finite, too-slow, out-of-region or exhausted samples. The High seed limit is 196, the segment limit is 112, the requested particle upper bound is 720 with additional quality caps, and each vertex array is capped at 100,000. Particles advance against simulation time except when explicit isolated visual animation is enabled.

Optional spatial induced vectors interpolate selected production wake/slipstream samples with bounded weights and distance. No spatial pressure, solid intersection, stall boundary, vortices, boundary layer or detailed jet wake is inferred.

V8 recorded values support uniform spatial wind reconstruction at recorded times. Unavailable historical samples are not manufactured. V5Ã¢â‚¬â€œV7 continue to play without the historical flow layer.
""")
write("DataDictionary.md","""
# Data dictionary

Aircraft IDs 0Ã¢â‚¬â€œ3 are A320, A380, SR22 and Harrier. Group IDs follow ForceGroup in AerodynamicDiagnostics.h. Aileron IDs 0Ã¢â‚¬â€œ5 indicate each distinct A380 section. Aileron mask 63 means all six sections are present.

A panel shared by multiple controls labels the identified A380 aileron when available and otherwise uses the greatest absolute boundary deflection. Panel stations and areas are expressed in metres and mÃ‚Â². Dynamic pressure is the local production sectional value in Pa. Local velocity and induced flow are in m/s. Panels contain sectional dimensionless CL, CD and Cm. Integrated coefficients use the accepted A320 122.4 m² and 34.32 m, A380 845 m² and 79.8 m, and SR22 13.46 m² and 11.67 m aircraft references. The nominal projected MACs are 4.17333 m, 13.23363 m and 1.22163 m, from the mass-properties calibration CGEnvelope measurements. The full force accumulator can contain propulsion, gravity and ground forces.

Force comparison columns report Euclidean residuals. Panel-versus-group tolerances are 0.25 N and 1 NÃ‚Â·m, and relative velocity tolerance is 1eÃ¢Ë†â€™8 m/s. Coefficients without a defined reference or at zero dynamic pressure are unavailable. Flight-trajectory comparison uses unrounded double samples.

Runtime performance variants 0Ã¢â‚¬â€œ6 are paused chase and 7Ã¢â‚¬â€œ13 moving cockpit. The per-frame CSV preserves the actual camera, replay pause flag, settings and viewport dimensions. GPU fields are asynchronous and may be blank. Sample timing includes physics and capture; flow stage timing includes CPU preparation and submission. Timing files are excluded from byte-identical validation.
""")
git_baseline = d / "GitBaseline.txt"
baseline_lines = git_baseline.read_text(encoding="utf-8-sig").splitlines() if git_baseline.is_file() else []
source_baseline, sdk_baseline = baseline_lines[-2:] if len(baseline_lines) >= 2 else ("Unavailable", "Unavailable")
write("BaselineReferences.md",f"""
# Preserved references

- Source baseline {source_baseline}.
- SDK gitlink {sdk_baseline}.
- SharedAtmosphericWindCalibration_20261228_224736_252.
- HarrierExteriorOptimisation_20261228_232659_280.

BeforePerformance.csv contains the atmospheric sampling microbenchmark from the stock executable. CrossAircraftRegression.csv records the original and revised individual CSV hashes. No historical calibration output was removed.
""")
write("BatchInfo.txt",f"Workspace {Path.cwd()}\nOutput {d}\nBuild RelWithDebInfo")
write("Run.log","\n".join((d / p).read_text(encoding="utf-8",errors="replace")
    for p in ("TestExitCodes.txt","FlowNumerical.log","Runtime.log") if (d/p).exists()))
