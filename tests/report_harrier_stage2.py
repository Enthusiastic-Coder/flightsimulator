"""Report and verify the Stage 2 Harrier conventional calibration evidence."""
import argparse
from collections import Counter
import csv
import hashlib
import html
import json
import math
from pathlib import Path
import shutil
import statistics
import zipfile

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory",type=Path)
parser.add_argument("stage1_directory",type=Path)
parser.add_argument("--package",action="store_true")
args=parser.parse_args()
root=args.directory.resolve(strict=True)
stage1=args.stage1_directory.resolve(strict=True)
before,after,repeat=(root/k for k in ("Before","After","Repeat"))
matched_stock=(root/"BeforeMatched/success.txt").is_file()
if matched_stock:
    before=root/"BeforeMatched"
colors=("#55d2e5","#ffab56","#aad778","#d29cf0")

def read(path):
    if not path.is_file(): return []
    with path.open(encoding="utf-8-sig",newline="") as f: return list(csv.DictReader(f))

def table(name,fields,records):
    with (root/name).open("w",encoding="utf-8",newline="") as f:
        writer=csv.writer(f)
        writer.writerow(fields)
        writer.writerows(records)

def save(name,records):
    fields=list(dict.fromkeys(k for r in records for k in r)) or ["status"]
    table(name,fields,([r.get(k,"") for k in fields] for r in records))

def doc(name,content):
    (root/name).write_text(content.strip()+"\n",encoding="utf-8")

def val(row,key):
    return float(row[key])

def sha(path):
    with path.open("rb") as f: return hashlib.file_digest(f,"sha256").hexdigest()

def compare(a,b):
    result=[]
    for relative in sorted({p.relative_to(a) for p in a.rglob("*.csv")} |
                           {p.relative_to(b) for p in b.rglob("*.csv")}):
        if any(x in relative.name.lower() for x in ("timing","performance")):
            result.append((relative.as_posix(),"wall-clock excluded","",""))
            continue
        p,q=a/relative,b/relative
        left=sha(p) if p.is_file() else ""
        right=sha(q) if q.is_file() else ""
        result.append((relative.as_posix(),"missing" if not left or not right else "identical" if left==right else "differs",left,right))
    return result

def sourced(a,b):
    return [dict(r,build=label) for label,folder in (("Stage1",before),("Stage2",after))
            for r in read(folder/a) if b(r)]

def plot(name,title,xlabel,ylabel,series):
    points=[pt for _,xy in series for pt in xy if all(math.isfinite(v) for v in pt)]
    if not points: return
    x0,y0,x1,y1=82,65,770,408
    xmin,xmax=min(x for x,_ in points),max(x for x,_ in points)
    ymin,ymax=min(y for _,y in points),max(y for _,y in points)
    xr=xmax-xmin or 1; yr=ymax-ymin or 1
    ypos=lambda y:y1-(y-ymin)/yr*(y1-y0)
    xpos=lambda x:x0+(x-xmin)/xr*(x1-x0)
    text=lambda x,y,v:f'<text x="{x}" y="{y}" fill="#d7e4ec" font-family="Segoe UI, sans-serif" font-size="12">{html.escape(v)}</text>'
    out=['<svg xmlns="http://www.w3.org/2000/svg" width="810" height="490" viewBox="0 0 810 490">',
         '<rect width="100%" height="100%" fill="#101b27"/>',text(38,30,title)]
    for i in range(6):
        x=x0+(x1-x0)*i/5; y=y1-(y1-y0)*i/5
        out.extend([f'<path d="M{x},{y0}V{y1} M{x0},{y}H{x1}" stroke="#364556" fill="none"/>',
                    text(x-14,y1+18,f"{xmin+xr*i/5:.3g}"),text(x0-50,y+3,f"{ymin+yr*i/5:.3g}")])
    out.extend([text(x0,y0-10,ylabel),text((x0+x1)/2-65,y1+40,xlabel)])
    for i,(label,xy) in enumerate(series):
        fill=colors[i%len(colors)]
        chain=" ".join(f"{xpos(x):.3f},{ypos(y):.3f}" for x,y in xy if all(math.isfinite(v) for v in (x,y)))
        out.extend([f'<polyline points="{chain}" stroke="{fill}" stroke-width="2.1" fill="none"/>',
                    f'<rect x="{90+i*179}" y="466" width="12" height="9" fill="{fill}"/>',text(108+i*179,475,label)])
    doc(name,"\n".join(out+["</svg>"]))

polars=sourced("WholeAircraftPolars.csv",lambda _:True)
ref=read(after/"AerodynamicReferenceQuantities.csv")[0]
save("GeometryAudit.csv",sourced("GeometryAndSectionLoads.csv",lambda r:r["series"]=="geometry"))
shutil.copyfile(after/"AerodynamicReferenceQuantities.csv",root/"AerodynamicReferenceQuantities.csv")
save("WholeAircraftPolars.csv",polars)
save("CleanWingPolars.csv",[r for r in polars if r["series"]=="attached" and r["detent"]=="0"])
save("FlapPolars.csv",[r for r in polars if r["series"]=="flap" or r["series"]=="attached" and r["detent"]!="0"])
save("DownwashCalibration.csv",[r for r in polars if r["series"] in ("attached","flap") and r["tas_mps"]=="80"])
save("HorizontalTailPolars.csv",sourced("GeometryAndSectionLoads.csv",lambda r:r["group"] in ("2","3") and r["series"] in ("attached","stabilator")))
save("VerticalTailAudit.csv",sourced("GeometryAndSectionLoads.csv",lambda r:r["group"]=="4" and r["series"]=="fin"))
save("IncidenceTransformAudit.csv",sourced("GeometryAndSectionLoads.csv",lambda r:r["panel"]=="21" and r["series"]=="full_angle"))
save("IncidenceContinuityTests.csv",sourced("GeometryAndSectionLoads.csv",lambda r:r["panel"]=="21" and r["series"]=="full_angle" and abs(abs(val(r,"alpha_deg"))-90)<=8))
save("PitchingMomentContinuity.csv",sourced("GeometryAndSectionLoads.csv",lambda r:r["group"]=="4" and r["series"]=="fin" and abs(val(r,"beta_deg"))<=.02))
save("StabilatorEffectiveness.csv",[r for r in polars if r["series"]=="stabilator"])
save("NeutralReturnTests.csv",sourced("GeometryAndSectionLoads.csv",lambda r:r["group"] in ("2","3") and r["series"]=="stabilator" and r["stabilator_deg"]=="0"))
force_cols=["build","series","tas_mps","alt_m","alpha_deg","detent","flap_deg","wing_lift_n","tail_lift_n","lift_n",
            "drag_n","profile_drag_n","induced_drag_n","control_drag_n","other_aero_drag_along_n","thrust_n","force_reconciliation_n"]
moment_cols=force_cols[:7]+["intrinsic_pitch_nm","arm_pitch_nm","pitch_nm","roll_nm","yaw_nm","moment_reconciliation_nm"]
table("AerodynamicForceBreakdown.csv",force_cols,([r.get(k,"") for k in force_cols] for r in polars))
table("AerodynamicMomentBreakdown.csv",moment_cols,([r.get(k,"") for k in moment_cols] for r in polars))
save("WindTunnelForceConsistency.csv",[{k:r[k] for k in ("build","series","alpha_deg","tas_mps","force_reconciliation_n","moment_reconciliation_nm","panel_max_profile_power_w")} for r in polars])

derivatives=[]
for series,param in (("alpha","alpha_deg"),("stabilator","stabilator_deg"),("q","pitch_rate_radps"),("speed","tas_mps")):
    for build in ("Stage1","Stage2"):
        for speed in (80,100):
            cases=[r for r in polars if r["build"]==build and r["series"]==f"derivative_{series}" and (val(r,"tas_mps")>90)==(speed==100)]
            if len(cases)<3: continue
            ordered=sorted(cases,key=lambda r:val(r,param))
            center=len(ordered)//2
            for i in range(center):
                low,high=ordered[center-i-1],ordered[center+i+1]
                delta=val(high,param)-val(low,param)
                converted=math.radians(delta) if series in ("alpha","stabilator") else delta
                derivatives.append((build,speed,series,delta/2,"per rad" if series in ("alpha","stabilator") else
                    "per rad/s" if series=="q" else "per m/s",*((val(high,k)-val(low,k))/converted for k in ("cl","cd","cm"))))
headers=["build","speed_group","input","half_step_in_csv_units","derivative_units","dCL","dCD","dCm"]
for n in ("LongitudinalDerivatives.csv","DerivativeStepSensitivity.csv"): table(n,headers,derivatives)
equilibrium=[]
for group in ("clean","approach"):
    for series,param in (("alpha","alpha_deg"),("stabilator","stabilator_deg"),("q","pitch_rate_radps")):
        data=sorted((r for r in polars if r["series"]==f"equilibrium_{group}_{series}"),key=lambda r:val(r,param))
        if len(data)!=5: continue
        for i in (0,1):
            lo,hi=data[i],data[-i-1]
            delta=val(hi,param)-val(lo,param)
            converted=math.radians(delta) if series!="q" else delta
            equilibrium.append((group,series,delta/2,"per rad/s" if series=="q" else "per rad",
                                *((val(hi,k)-val(lo,k))/converted for k in ("cl","cd","cm"))))
table("EquilibriumDerivatives.csv",["case","input","half_step_in_csv_units","derivative_units","dCL","dCD","dCm"],equilibrium)
trims=sourced("ExtendedTrimMatrix.csv",lambda r:True)
save("ExtendedTrimMatrix.csv",trims)
save("ConventionalTrimComparison.csv",[r for r in trims if r["case"].startswith("Forward_")])
save("ApproachIdleThrust.csv",[r for r in trims if val(r,"gamma_deg")<0])
save("RemainingLateralAsymmetry.csv",[{k:r[k] for k in ("build","case","status","roll_residual_nm","yaw_residual_nm")} for r in trims if r.get("roll_residual_nm")])
if (after/"TrimEnvelope.csv").is_file(): shutil.copyfile(after/"TrimEnvelope.csv",root/"TrimEnvelope.csv")
envelope=read(root/"TrimEnvelope.csv")
best=max((val(r,"normal_n") for r in envelope if r.get("normal_n")),default=float("nan"))

scopes=[]
for build,folder in (("Stage1",root/"Stage1"),("Stage2",root/"Stage2Scope")):
    scopes += [dict(r,build=build) for r in read(folder/"Cases.csv")]
for name,pattern in (("HoverRegression.csv","Hover"),("TransitionRegression.csv","Transition")):
    save(name,[r for r in scopes if r["case"].startswith(pattern)])
save("HoverEquilibriumComparison.csv",[dict(r,build=build) for build,folder in (("Stage1",root/"Stage1"),("Stage2",root/"Stage2Scope"))
                                     for r in read(folder/"FixedState.csv") if r["family"]=="VerticalForceBalance"])
dyn=sourced("LongitudinalDynamics.csv",lambda _:True)
save("DynamicCaseSummary.csv",dyn)
paired_cases={}
for row in dyn:
    if row["case"].startswith("Matched"):
        paired_cases.setdefault(row["case"],{})[row["build"]]=row
paired=[]
for name, pair in paired_cases.items():
    if {"Stage1","Stage2"} <= pair.keys():
        stock,revised=pair["Stage1"],pair["Stage2"]
        paired.append(dict(case=name, **{
            f"{build}_{field}":row[field]
            for build,row in (("stage1",stock),("stage2",revised))
            for field in ("status","actual_s","end_tas_mps","peak_abs_pitch_deg","peak_abs_roll_deg",
                          "peak_rate_radps","min_alt_m")
        }))
save("MatchedDynamicsComparison.csv",paired)
trace_summary=[]
for result in dyn:
    if result["build"]!="Stage2": continue
    trace=read(after/(result["case"]+".csv"))
    if not trace: continue
    start,end=trace[0],trace[-1]
    duration=val(end,"t_s")-val(start,"t_s")
    speed0,speed1=(math.hypot(val(r,"horiz_mps"),val(r,"vertical_mps")) for r in (start,end))
    e=lambda r,v:9.80665*val(r,"alt_m")+.5*v*v
    trace_summary.append((result["case"],result["status"],duration,val(end,"tas_mps")-val(start,"tas_mps"),
        e(end,speed1)-e(start,speed0),math.degrees(math.atan2(val(end,"vertical_mps"),val(end,"horiz_mps"))),
        val(end,"pitch_rate_radps"),val(end,"roll_deg"),val(end,"vertical_mps")))
table("LongitudinalResponseMetrics.csv",["case","status","duration_s","tas_change_mps","specific_ground_mechanical_energy_change_j_kg",
    "final_path_deg","end_pitch_rate_radps","end_roll_deg","end_vertical_mps"],trace_summary)
profiles=[]
for label,folder in (("Stage1",root/"Stage1"),("Stage2",root/"Stage2Scope")):
    profiles.extend(dict(r,build=label) for r in read(folder/"DragCoefficientSweep.csv") if
                    r["probe"] in ("panel_pole","low_speed") and r["panel_id"]=="21")
save("ProfileDragRegression.csv",profiles)
stalls=[]
for b in ("Stage1","Stage2"):
    for detent in range(3):
        data=[r for r in polars if r["build"]==b and r["series"]=="attached" and r["detent"]==str(detent) and r["tas_mps"]=="80"]
        if not data: continue
        peak=max(data,key=lambda r:val(r,"cl"))
        cl=val(peak,"cl")
        stall=math.sqrt(2*8000*9.80665/(val(peak,"density")*val(ref,"projected_area_m2")*cl))
        stalls.append((b,peak["flap_deg"],peak["alpha_deg"],cl,stall,stall/.514444))
table("StallEstimateComparison.csv",["build","flap_deg","peak_alpha_deg","sampled_untrimmed_whole_aircraft_CLmax",
                                    "simulated_1g_tas_mps","simulated_1g_tas_kt"],stalls)
rep=compare(after,repeat)
cross=compare(stage1/"RegressionFinal",root/"RegressionFinal")
for name,data in (("DeterminismComparison.csv",rep),("CrossAircraftRegression.csv",cross)):
    table(name,["file","result","baseline_sha256","comparison_sha256"],data)
changed=[]
for relative,status,_,_ in cross:
    if status!="differs": continue
    if "harrier" in relative.lower():
        changed.append((relative,"Harrier trace"))
        continue
    def without_harrier(base):
        return [row for row in read(base/relative) if not any("harrier" in (v or "").lower() for v in row.values())]
    state="Non-Harrier rows match" if without_harrier(stage1/"RegressionFinal")==without_harrier(root/"RegressionFinal") else "Inspect"
    changed.append((relative,state))
table("CrossAircraftChangedFiles.csv",["file","result"],changed)
vis=[]
for b,d in (("Stage1","VisualBefore"),("Stage2","Visual")):
    vis.extend(dict(r,build=b) for r in read(root/d/"VisualVerification.csv"))
save("VisualVerification.csv",vis)
statuses=(root/"Status.txt").read_text(encoding="utf-8-sig",errors="replace").splitlines()
table("TestManifest.csv",["test","status","evidence"],
      [(r["case"],r["status"],"DynamicCaseSummary.csv") for r in dyn] +
      [(r["case"],r["status"],"ExtendedTrimMatrix.csv") for r in trims] +
      [(r["test"],r["result"],r["build"]+" visual") for r in vis] +
      [(r.rpartition(" exit ")[0],r.rpartition(" exit ")[2],"Status.txt") for r in statuses if " exit " in r])
timing=[dict(r,build="Stage1",condition="same low-height conventional seed" if r["scenario"]=="conventional"
             else "Stage 1 aligned former pole") for r in read(stage1/"Revised/EvaluationTiming.csv")]
timing += sourced("EvaluationTiming.csv",lambda _:True)
save("PerformanceComparison.csv",timing)

for k in ("cl","cd","cm","l_over_d","left_downwash_mps"):
    series=[]
    for b,flap in (("Stage1",0),("Stage2",0),("Stage1",1),("Stage2",1)):
        points=[(val(r,"alpha_deg"),val(r,k)) for r in polars if r["series"]=="attached" and r["tas_mps"]=="80"
                and r["build"]==b and r["detent"]==str(flap) and r.get(k)]
        series.append((f"{b} / {'25°' if flap else '5°'}",points))
    plot(k+"_versus_alpha.svg","Nominal Harrier, 80 m/s TAS", "Body incidence (°)",k,series)
series=[]
for b,flap in (("Stage1",0),("Stage2",0),("Stage1",1),("Stage2",1)):
    series.append((f"{b} / {'25°' if flap else '5°'}",[(val(r,"cd"),val(r,"cl")) for r in polars
                   if r["series"]=="attached" and r["tas_mps"]=="80" and r["build"]==b and r["detent"]==str(flap)]))
plot("drag_polar.svg","Harrier drag polar, 80 m/s TAS","CD","CL",series)
plot("wing_and_tail_loading.svg","Harrier wing and tail lift, 80 m/s TAS","Body incidence (°)","Force (N)",
      [(b+" "+name,[(val(r,"alpha_deg"),val(r,k)) for r in polars if r["series"]=="attached" and r["tas_mps"]=="80" and r["build"]==b and r["detent"]=="1"])
      for b in ("Stage1","Stage2") for name,k in (("wing","wing_lift_n"),("tail","tail_lift_n"))])
plot("stabilator_effectiveness.svg","Actual stabilator angle, 100 m/s TAS","Stabilator angle (°)","Pitch moment (N·m)",
      [(b,sorted((val(r,"stabilator_deg"),val(r,"pitch_nm")) for r in polars if r["series"]=="stabilator" and r["build"]==b))
      for b in ("Stage1","Stage2")])

trim_text=[]
for r in trims:
    if r["case"] in ("Forward_CleanTrim","Forward_ApproachTrim","Approach_90") and r.get("aoa_deg"):
        trim_text.append(f"| {r['build']} | {r['case']} | {r['status']} | {val(r,'aoa_deg'):.4f}° | {val(r,'stabilator_deg'):.4f}° | {val(r,'throttle_pct'):.3f}% |")
trim_text="\n".join(trim_text)
stats=Counter(r[1] for r in rep)
cross_stats=Counter(r[1] for r in cross)
visual_stats=Counter(r["result"] for r in vis)
scope_summary=Counter(r["status"] for r in scopes if r["build"]=="Stage2")
max_power=max(val(r,"panel_max_profile_power_w") for r in polars if r["build"]=="Stage2")
max_force_residual=max(val(r,"force_reconciliation_n") for r in polars if r["build"]=="Stage2")
max_moment_residual=max(val(r,"moment_reconciliation_nm") for r in polars if r["build"]=="Stage2")
drag_pole=[val(r,"profile_n") for r in profiles if r["build"]=="Stage2" and r["probe"]=="panel_pole"]
hover=next(r for r in read(root/"Stage2Scope/FixedState.csv") if r["family"]=="VerticalForceBalance" and r["alt_m"]=="300")
timing_text=[]
for key in sorted({r["condition"] for r in timing if r["build"]=="Stage2" and r.get("physics_step_ns")}):
    costs=[]
    for build in ("Stage1","Stage2"):
        chunk=[r for r in timing if r.get("condition")==key and r["build"]==build and r.get("physics_step_ns")]
        if chunk:
            physics,flow=(statistics.median(val(r,c) for r in chunk)/1000
                          for c in ("physics_step_ns","flow_capture_step_ns"))
            costs.append(f"{build} {physics:.1f} μs without capture and {flow:.1f} μs with capture")
    timing_text.append(f"- {float(key):.3f} m/s. " + ". ".join(costs) + ".")
timing_text="\n".join(timing_text)
dynamic_scope=(f"MatchedDynamicsComparison.csv includes {len(paired)} paired cases starting with the same Stage 1 controls and aircraft states."
               if matched_stock else "The full repeat compares revised trajectories. Stock runs cover the original cases.")
timing_scope=("The matched timings use identical diagnostic conditions and the same RelWithDebInfo configuration."
              if matched_stock else "The archived stock former-pole geometry was set from its local flow vector. Its whole-pass figures are contextual.")
approach=next(r for r in trims if r["case"]=="Approach_90" and r["build"]=="Stage2")
dynamic_status=Counter(r["status"] for r in dyn if r["build"]=="Stage2")
doc("EngineeringReport.md", f"""
# Harrier Stage 2 conventional aerodynamics

## Result

The production model now resolves incidence in the local chord and normal plane and separates attached circulation, profile drag and intrinsic moment. It uses the existing sectional forces, rigid-body integrator and Harrier actuators. Stage 1 profile drag remains dissipative.

The projected wing area is **{val(ref,'projected_area_m2'):.3f} m²**, span **{val(ref,'span_m'):.3f} m** and area-weighted chord **{val(ref,'mac_m'):.3f} m**. These are simulator references. The mass is {val(ref,'mass_kg'):.0f} kg. Only this nominal authored load is available for direct comparison. The public AV-8B data supports identification of the general family and configuration. The source section polars lack aircraft-specific validation.

## Conventional trim

| Build | Condition | Outcome | AoA | Stabilator | Throttle |
|---|---|---|---:|---:|---:|
{trim_text}

The archived approach point remains in the matrix at its original 80.263466 m/s and 1,500 m. The fixed-incidence bracket analysis balanced along force and pitch wherever a bracket existed. Its best normal-force residual was **{best/1000:.2f} kN**. The 90 m/s approach at 1,000 m is a separate converged simulator case. TrimEnvelope.csv preserves unavailable brackets. The rolling and yawing residuals remain in the trim tables.

At 90 m/s the approach required {val(approach,'required_thrust_n')/1000:.2f} kN of thrust. Idle produced {val(approach,'idle_thrust_n')/1000:.2f} kN and an along-path residual of {val(approach,'idle_along_residual_n')/1000:.2f} kN with the trim geometry held. A pitch and vertical-plane equilibrium still left {val(approach,'roll_residual_nm')/1000:.2f} kN·m of roll moment. ApproachIdleThrust.csv records these and the other tested conditions.

The trajectories record airspeed, attitude, nozzle, control state and energy. They include small and moderate stabilator pulses, throttle changes, pitch-rate, speed and incidence offsets, flap detent changes, vertical gusts and a 120 Hz repeat. {dynamic_scope} Revised statuses were {dict(dynamic_status)}. Test guards and open-loop lateral divergence limit interpretation of longer longitudinal responses.

## Incidence, loads and scope checks

The maximum sampled Stage 2 profile power was **{max_power:.3g} W**. The former Stage 1 pole at about −80.685° local incidence and 2.885 m/s now produces **{min(drag_pole,default=float('nan')):.3g}–{max(drag_pole,default=float('nan')):.3g} N** in the matched controlled probes. The new value follows from a different high-angle flap and separated polar. The Stage 1 positive pressure-drag mapping remains intact. The maximum production accumulator discrepancies in the Stage 2 fixed states were {max_force_residual:.3g} N and {max_moment_residual:.3g} N·m.

The revised hover/transition scope batch reported {dict(scope_summary)}. Stationary 300 m hover requires **{val(hover,'throttle_pct'):.6f}%** with **{val(hover,'engine_pitch_nm')/1000:.3f} kN·m** pitch and **{val(hover,'engine_roll_nm')/1000:.3f} kN·m** roll. The wake model covers wing-generated conventional circulation. Engine exhaust, ground effect and flight-control response were outside this calibration.

The intended use is conventional subsonic simulator flight near the sampled trim and polar conditions. The all-incidence extension provides bounded loads for reversed and strongly separated flow. Stall onset, transonic loads, separated wake structure and coupled VTOL motion remain qualitative estimates. The historical approach failure is retained as a calibration limitation.

## Verification

- Deterministic CSV comparison: {dict(stats)}. Timing is recorded separately.
- Cross-aircraft comparison against the Stage 1 accepted runs: {dict(cross_stats)}. See CrossAircraftChangedFiles.csv for mixed tables and Harrier-only traces.
- Runtime checks across stock and revised builds: {dict(visual_stats)}. These are scripted Qt and OpenGL runs. They include F11 isolate and live views, native replay, LOD rendering and revised offscreen composition.
- The first new CTest compared wing/tail/fin panel sums directly against a total that also included the authored rolling-gear drag. The corrected assertion includes the independent gear wrench. No gear forces were changed to satisfy the assertion.
- A standalone stock mirror hit MSVC error C1902 during compiler detection. The matching stock build used the established simulator build configuration with Stage 1 production sources and the expanded measurement harness.
- The derivative and stall tables use fixed-state simulator samples. Limited trace length and lateral divergence make standalone phugoid and short-period fits unreliable here.

## Cost

{timing_text}

These isolated production force-step samples use zero integration duration. {timing_scope} The small timing batches show scheduling noise, including occasional capture medians below the corresponding uncaptured median. They do not establish a general speedup. Per-strip and full global-step timing comparisons remain incomplete.
""")
doc("ExecutiveSummary.md", f"""
# Executive summary

The Harrier now uses full section incidence, a bounded separated-flow estimate, independent flap increments, full-planform stabilator orientation and a paired wing-to-tail wake. Profile drag stays passive and the hover propulsion balance remains at the Stage 1 reference.

- {dict(stats)} in the deterministic comparison.
- {dict(cross_stats)} in cross-aircraft validation.
- {dict(visual_stats)} in scripted runtime checks.
- The 100 m/s clean cruise and 90 m/s approach converged. The exact historical 80.26 m/s three-degree approach lacks an equilibrium in the tested solver and sweep. Roll imbalance and unresolved hover instability remain visible.

See EngineeringReport.md for the comparison and scope limits.
""")
doc("ReferenceSources.md", """
# Reference sources

- [U.S. Navy AV-8B technical inventory](https://www.history.navy.mil/content/dam/nhhc/research/histories/naval-aviation/naval-aircraft/current-aircraft-inventory/pdf/av-8b.pdf#page=4) documents the Harrier II configuration, published 230 ft² wing area, Pegasus installation, four nozzles and single-slotted flap architecture.
- [NASA TM 88376](https://ntrs.nasa.gov/api/citations/19880003981/downloads/19880003981.pdf#page=4) describes research Harrier variants and the use of wind tunnel data in full-envelope modelling. No flight-performance, propulsion or ground-effect tables from it were incorporated.
- [NACA TN 3911](https://ntrs.nasa.gov/citations/19930084818) gives the context for the swept finite-wing slope approximation already present in SweptWingAerodynamics.h.
- [NACA report on downwash behind plain and flapped wings](https://ntrs.nasa.gov/search.jsp?R=19930091722) relates wake to circulation and geometry. Its higher-aspect-ratio chart values were not used as direct Harrier calibration data.
- [Embry-Riddle finite-wing aerodynamics](https://eaglepubs.erau.edu/introductiontoaerospaceflightvehicles/chapter/finite-wing-characteristics/) gives the induced-drag and circulation context. [NASA Glenn inclination effects](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/inclination-effects-on-drag/) describes projected-area drag and separated-flow limitations.

Measured simulator geometry and authored source polars are distinct from documented aircraft data. Unknown origin of the .afl samples prevents an aircraft-specific polar claim.
""")
doc("HarrierVariantAudit.md",f"""
# Physical model identification

The a_8B part names, 105 kN nominal engine input, four Pegasus nozzles and tandem gear identify an AV-8B/Harrier II-inspired model. It cannot be assigned to a particular GR.7, GR.9 or AV-8B production block. The exterior is independent. The measured span {val(ref,'span_m'):.3f} m and projected area {val(ref,'projected_area_m2'):.3f} m² differ from the documented aircraft dimensions.

The authored controls use an inner translating flap with visual pivots, and one independently driven parent pitch surface per tail. The 60-panel geometry audit lists the neutral normals, projected areas, actual chord directions and force stations. Horizontal-tail pitch commands rotate the full authored surface about its existing parent hinge. The fin and lateral hinges were left as authored. Remaining roll and yaw asymmetries are quantified but not corrected here.

The 5°, 25° and scheduled 25–62° flap positions use the existing hydraulic schedule. The 62° controlled probes explicitly hold that deflection. These are simulator configuration labels.
""")
doc("MathematicalDerivation.md", """
# Section mathematics

Body axes are +X right, +Y up, −Z forward. Let u be point velocity relative to the local air, with ambient wind and tail wake subtracted once. Its components uc and un are resolved along the forward chord and actual section normal. The angle is atan2(−un,uc), explicitly zero when the projected speed vanishes. The ±180° seam is angular wrapping. The model uses sectional pressure ρ(uc²+un²)/2.

Angle knots in the authored section tables are interpolated directly. Their shape and provenance do not establish measured aircraft-level coefficients. The near-linear source slope is converted through the existing swept Helmbold helper. Near the source peak it blends toward the earlier finite section-magnitude limit. Mach dependence of the slope is bounded at 0.78. The separated estimate blends into sin(α)cos(α) lift and sin²(α) pressure drag with the authored 90° drag coefficient as a scale. It keeps the wrapped force continuous and avoids forward-slope extrapolation into reverse flow.

The old translating flap supplied one CL/CD multiplier. Affected strips now use separate increments. With chord fraction f and theta = acos(2f−1), thin-airfoil flap effectiveness is (π−theta+sin theta)/π. Camber increments use sin δ cos δ as a high-deflection estimate. Pressure drag uses projected flap chord and sin² δ. Quarter-chord moment uses the first two Fourier coefficients of the deflected camber line. These are provisional attached-flow approximations and do not resolve the published aircraft's slotted flow.

Intrinsic Cm retains the source and flap moment in attached flow and fades outside it. It is independent of the sign of CL. The resultant moment sums r×F and the chord/normal intrinsic couple. Profile CD retains the bounded positive Stage 1 mapping and opposes local relative velocity. Circulation-dependent induced drag enters once, separately from the separated pressure estimate.

Each wing supplies the area-weighted average of its computed wake. The own-side tail receives a finite trailing-vortex development factor from positive aft separation and attenuation from vertical offset. This is a conventional averaged approximation. Circulatory wake decays through high incidence and tends to zero with sectional speed.
""")
doc("DataDictionary.md", """
# Data dictionary

Areas, chords and span are simulator references in SI units. Angles are in degrees and pitch rates are dimensional rad/s. Whole-aircraft coefficients use ambient dynamic pressure and nominal projected reference geometry. Coefficients at zero freestream pressure are left blank. Wing and tail lift are reported in N. Whole-aircraft aerodynamic forces include the existing separately attributed gear drag, with gravity and engine contributions excluded. Trim residuals include all forces required for equilibrium.

Profile power is the actual profile force dotted with its corresponding local aircraft-minus-air velocity. It excludes other forces. Downwash is the area-weighted section-local body Y velocity at the horizontal tails. Dynamic specific energy uses ground-relative translational velocity and altitude, and is distinct from air-relative profile dissipation.

Derivative plots use central differences and retain sample spacing. Reported angle derivatives use radians and rate derivatives use dimensional rad/s. Stall estimates use an untrimmed whole-aircraft sampled CL peak at the recorded density. The archives contain estimates, not operating limitations.

Byte-identical repeat raw telemetry stays in the result directory. The ZIPs carry representative raw evidence and the hashes of the compared runs.
""")

# Authored endpoints and control hinges supplement the production panel export.
# Match the source quad ordering used by JSONRigidBodyBuilder.
setup=Path("Models/Harrier/setup.json")
if setup.is_file():
    lines=[s.strip() for s in setup.read_text().splitlines() if s.strip() and not s.lstrip().startswith(("//",";"))]
    group=""; strip=-1; planforms=[]; controls=[]
    for i,line in enumerate(lines):
        if line=="beginAeroFG": group=lines[i+1].split(":")[0]; strip=-1
        elif line=="beginSection": strip+=1
        elif line in ("setSection","addControlSurface") and group:
            corners=[tuple(float(x) for x in s.split()[:3]) for s in lines[i+1:i+5]]
            a,b,c,d=corners
            add=lambda x,y:tuple(i+j for i,j in zip(x,y))
            div=lambda x,t:tuple(i/t for i in x)
            sub=lambda x,y:tuple(i-j for i,j in zip(x,y))
            length=lambda x:math.sqrt(sum(i*i for i in x))
            ch0,ch1=sub(d,a),sub(c,b)
            if line=="setSection":
                axis=1 if group=="vertical_tail" else 0
                width=abs(((a[axis]+d[axis])-(b[axis]+c[axis]))*.5)
                quarter=abs((a[2]+.75*ch0[2])-(b[2]+.75*ch1[2]))
                half=abs((a[2]+.5*ch0[2])-(b[2]+.5*ch1[2]))
                avg=div(add(ch0,ch1),2)
                incidence=math.degrees(math.atan2(avg[1],-avg[2])) if axis==0 else ""
                planforms.append((group,strip,width,length(ch0),length(ch1),
                                  math.degrees(math.atan2(quarter,width)),math.degrees(math.atan2(half,width)),incidence,
                                  *tuple(v for corner in corners for v in corner)))
            else:
                axis=sub(b,a); hinge=div(axis,length(axis)) if length(axis) else axis
                controls.append((group,strip,length(axis),length(ch0),length(ch1),*a,*hinge))
    table("AuthoredPlanformGeometry.csv",["group","strip","projected_span_m","chord_end0_m","chord_end1_m",
          "quarter_chord_sweep_deg","half_chord_sweep_deg","mean_chord_incidence_deg",*(f"{c}_{v}_m" for c in range(4) for v in "xyz")],planforms)
    table("ControlGeometryAudit.csv",["group","strip","hinge_span_m","control_chord_end0_m","control_chord_end1_m",
          "hinge_origin_x_m","hinge_origin_y_m","hinge_origin_z_m","axis_x","axis_y","axis_z"],controls)

def archives():
    top={p for p in root.iterdir() if p.is_file() and p.suffix in {".csv",".txt",".md",".log",".svg"}
         and "Settings" not in p.name and "Lastpos" not in p.name}
    full=set(top)
    for name in ("Before","BeforeMatched","After","Repeat","Stage1","Stage2Scope","VisualBefore","Visual"):
        for path in (root/name).rglob("*"):
            if not path.is_file(): continue
            canonical=(after/path.relative_to(repeat)) if name=="Repeat" else root/path.name
            if canonical.is_file() and canonical.stat().st_size==path.stat().st_size and sha(canonical)==sha(path): continue
            full.add(path)
    regression=root/"RegressionFinal"
    representative={
        "a380-aileron-calibration/LongitudinalTrim.csv",
        "a380-aileron-calibration/NeutralReturnTests.csv",
        "airbus-fbw-refinement/AlphaThresholdAudit.csv",
        "airbus-flare-validation/PhaseSummary.csv",
        "airbus-spoiler-scheduling/InterlockTests.csv",
        "atmosphere-validation/A320_BASE_A_Calm.csv",
        "sr22-equilibrium-followup/EquilibriumInitialisation.csv",
    }
    for name in representative | {name for name,_ in changed}:
        path=regression/name
        if path.is_file():
            full.add(path)
    unchanged_regression=sorted(p.relative_to(root).as_posix()
                                for p in regression.rglob("*.csv") if p not in full)
    review=top | {p for p in full if p.parent.name in ("Visual","VisualBefore") or
       p.parent in (before,after,root/"Stage1",root/"Stage2Scope") and p.name.startswith(("Forward_CleanTrim",
       "Forward_ApproachTrim","Approach_90","MatchedClean_Undisturbed","MatchedApproach_Undisturbed",
       "MatchedApproach_Idle","MatchedClean_ModerateStabilatorPulse","Hover_MaxPower","Transition_ForwardToVertical",
       "Transition_VerticalToForward","LongitudinalBalance","DragCoefficientSweep","LongitudinalDynamics",
       "TrimEnvelope","GeometryAndSectionLoads"))}

    def pack(files,manifest_name,output):
        entries=[{"path":p.relative_to(root).as_posix(),"bytes":p.stat().st_size,"sha256":sha(p)} for p in sorted(files)]
        content={"entry_count":len(entries)+1,"files":entries,
                 "omitted":sorted(p.relative_to(root).as_posix() for p in full-files),
                 "regression_raw_retained_locally":unchanged_regression}
        manifest=root/manifest_name
        manifest.write_text(json.dumps(content,indent=2)+"\n",encoding="utf-8")
        with zipfile.ZipFile(output,"w",zipfile.ZIP_DEFLATED,compresslevel=5) as dest:
            for entry in entries: dest.write(root/entry["path"],entry["path"])
            dest.write(manifest,manifest.name)
        with zipfile.ZipFile(output) as dest:
            assert dest.testzip() is None
            assert len(dest.namelist())==content["entry_count"]
            assert set(dest.namelist())=={row["path"] for row in entries}|{manifest.name}
            assert json.loads(dest.read(manifest.name))==content
            for entry in entries:
                assert dest.getinfo(entry["path"]).file_size==entry["bytes"]
                with dest.open(entry["path"]) as stream:
                    assert hashlib.file_digest(stream,"sha256").hexdigest()==entry["sha256"]
        return {"path":str(output),"bytes":output.stat().st_size,"entries":content["entry_count"],
                "CRC":"pass","SHA256":"pass","read_back":"pass","file_count":"pass"}

    result=[pack(full,"ArchiveManifest.json",root.with_suffix(".zip")),
            pack(review,"ReviewArchiveManifest.json",root.with_name(root.name+"_Review.zip"))]
    doc("ArchiveVerification.json",json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))

if args.package:
    archives()
