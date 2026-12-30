"""Review Stage 1 telemetry. Run with the timestamped results folder as argument."""
from collections import Counter, defaultdict
import csv
import json
from math import sqrt
from pathlib import Path
from statistics import mean, median, quantiles
import sys
from report_harrier_stage6 import archive, comparison, rows, write_rows
from report_harrier_stage8 import frame_statistics

root = Path(sys.argv[1]).resolve()


def save(name, records):
    if records:
        write_rows(root / (name + ".csv"), records)


def percentiles(values):
    tail = quantiles(values, n=100, method="inclusive") if len(values)>1 else values*99
    return dict(samples=len(values), median=median(values), p95=tail[94], p99=tail[98])


def analyse(case):
    name = case["test"]
    path = root/"Run"/"Telemetry"/(name+".csv")
    if not path.exists():
        return case, []
    data = rows(path)
    hz = round(1/float(data[1]["seconds"]))
    end = data[-1]
    result = dict(case, hz=hz, final_state=end["ap_state"], reason=end["ap_reason"])
    events = []
    active = []
    for i,r in enumerate(data):
        if r["ap_active"]=="1":
            active.append(i)
        if i and (r["ap_state"], r["ap_reason"]) != (data[i-1]["ap_state"], data[i-1]["ap_reason"]):
            events.append(dict(test=name,time_s=r["seconds"],old=data[i-1]["ap_state"],new=r["ap_state"],
                               reason=r["ap_reason"],override=r["manual_override"],
                               **{key:r[key] for key in ("ref_pitch_deg","ref_bank_deg","processed_pitch","processed_roll",
                                                          "ap_delta_g","pilot_nz","protected_nz","roll_demand_degps","flags")},
                               **{"delta_"+k:float(r[k])-float(data[i-1][k]) for k in
                                  ("nz_demand","roll_demand_degps","elevator_target_deg","elevator_actual_deg",
                                   "left_aileron_actual_deg","stabiliser_deg","engine_1_throttle_pct","engine_1_N1_pct")}))
    result.update(active_s=len(active)/hz,alpha_s=sum(int(r["flags"])&1 for r in data)/hz,
                  limited_s=sum(int(r["ap_limited"]) for r in data)/hz,
                  saturation_s=sum(bool(int(r["flags"])&96) for r in data)/hz,
                  manual_override=any(r["manual_override"]=="1" for r in data))
    for k in ("pitch_deg","bank_deg","altitude_m","tas_mps","heading_deg","gamma_deg","stabiliser_deg","thrust_N"):
        a,b=float(data[0][k]),float(end[k])
        result.update({"initial_"+k:a,"final_"+k:b,"drift_"+k:(b-a+180)%360-180 if k=="heading_deg" else b-a})
    for key in ("elevator_actual_deg","left_aileron_actual_deg","rudder_actual_deg","auto_ths_rate_degps",
                "spoiler_1_actual_deg","spoiler_3_actual_deg","Fx_N","Fy_N","Fz_N","Mx_Nm","My_Nm","Mz_Nm",
                "li_actual_deg","lm_actual_deg","lo_actual_deg","ri_actual_deg","rm_actual_deg","ro_actual_deg"):
        if key in end:
            result["max_abs_"+key]=max(abs(float(r[key])) for r in data)
    for k in ("engine_1_throttle_pct","engine_1_N1_pct","elevator_actual_deg"):
        x=[float(r[k]) for r in data]
        result["range_"+k]=max(x)-min(x)
    result["mean_abs_elevator_last5_deg"]=mean(abs(float(r["elevator_actual_deg"])) for r in data[-5*hz:])
    if active:
        result["capture_s"]=active[0]/hz
        for axis in ("pitch","bank"):
            key=axis+"_deg"
            err=[(i,float(data[i][key])-float(data[i]["ref_"+key])) for i in active]
            result["peak_"+key]=max(abs(e) for i,e in err)
            result["positive_"+key]=max(e for i,e in err)
            result["negative_"+key]=min(e for i,e in err)
            window=[e**2 for i,e in err if i>=active[0]+5*hz]
            if window:
                result["rms_"+key]=sqrt(mean(window))
            if active[-1]==len(data)-1:
                last=max((i for i,e in err if abs(e)>.5),default=active[0]-1)
                result["settled_from_s_"+axis]=(last+1)/hz if last<active[-1] else ""
    result["tracking"]="not sustained"
    if len(active)>5*hz and len(active)==len(data)-active[0]:
        result["tracking"]="pass" if (result["rms_pitch_deg"]<=2 and result["rms_bank_deg"]<=3 and
                                      case["status"]=="Completed") else "fail"
    return result,events


def numerical():
    save("DeterminismComparison",comparison(root/"Run",root/"Repeat"))
    metrics,events=[],[]
    for c in rows(root/"Run"/"Cases.csv"):
        m,e=analyse(c)
        metrics.append(m)
        events.extend(e)
    save("AttitudeResponse",metrics)
    save("ModeTransitionTests",events)
    for label,keys in {"EngagementTests":["AP CAP","AP INHIB"],"DisengagementTests":["AP OFF","AP INHIB"],
                       "GroundInhibitionTests":["Loaded wheels","Low or unavailable terrain clearance"],
                       "ManualTakeoverTests":["Pilot takeover","Manual trim"]}.items():
        save(label,[r for r in events if r["new"] in keys or r["reason"] in keys])
    for label,keys in {"CruiseStabilisation":["BASE_A","BASE_B"],"ApproachStabilisation":["BASE_C","BASE_D","REF_"],
                       "WindDisturbanceTests":["Gust","Crosswind","Protection"],"AutomaticTrimTests":["AutoTrim","Optional","TrimOverride"],
                       "SpoilerIntegrationTests":["Roll","SpoilersOff"],"A380AileronIntegrationTests":["A380"],
                       "ProtectionIntegrationTests":["Protection","Axis"],"CommandArbitrationTests":["Axis","Mouse","LawLoss","Cycle","DirectReject"],
                       "ReferenceCaptureTests":["Initial","Capture","Optional"]}.items():
        save(label,[r for r in metrics if any(k in r["test"] for k in keys)])
    save("LongDurationStabilisation",[r for r in metrics if float(r["seconds"])>=60])
    save("ControlSaturationTests",[r for r in metrics if r["saturation_s"]])
    for label,prefix in (("AngularRateResponse","peak_"),("ForceMomentConsistency","max_abs_"),
                         ("ThrottlePreservationTests","range_")):
        save(label,[{k:v for k,v in r.items() if k=="test" or k.startswith(prefix)} for r in metrics])
    save("BumplessTransferTests",[r for r in events if r["old"]=="AP OFF" or r["new"]=="AP OFF"])
    results=[]
    for r in metrics:
        if not any(k in r["test"] for k in ("Combined","Transfer")): continue
        base=next(s for s in metrics if s["test"]==r["test"].rstrip("0123456789")+"60")
        results.append(dict(test=r["test"],hz=r["hz"],**{"difference_"+k:r[k]-base[k] for k in
                            ("final_pitch_deg","final_bank_deg","final_altitude_m","final_tas_mps","active_s","capture_s")}))
    save("TimestepConvergence",results)
    times=defaultdict(list)
    for r in rows(root/"Run"/"StepPerformance.csv"):
        times[r["test"]].append(float(r["physics_us"]))
    save("PerformanceComparison",[dict(test=k,unit="us",**percentiles(v)) for k,v in times.items()])


def regress():
    prior = Path("build/harrier-stage9-current.txt").read_text(encoding="utf-8-sig").strip()
    old = Path(prior)
    mapping = {"harrier-stage9":"IntegratedOff","harrier-stage9-effect-on":"IntegratedOn",
               "harrier-stage9-effect-sweep":"PhaseBFinal","harrier-stage8b":"Stage8BAfter"}
    mapping.update({"harrier-stage"+str(i):"Stage%dAfter"%i for i in (2,5,6,7)})
    results=[]
    for done in sorted((root/"After").glob("*.done")):
        name=done.stem
        before=root/"Before"/name
        if not before.exists():
            before=old/mapping.get(name,"Cross/"+name)
            if not before.is_dir():
                before=old/"AdditionalCross"/"After"/name
        cache=root/"Comparisons"/(name+".csv")
        cache.parent.mkdir(exist_ok=True)
        if cache.exists():
            table=rows(cache)
        else:
            table=comparison(before,root/"After"/name)
            for r in table:
                if r["status"]=="Different":
                    f,g=before/r["file"],root/"After"/name/r["file"]
                    if f.stat().st_size==g.stat().st_size and f.stat().st_size<100000000 and sorted(f.read_bytes().splitlines())==sorted(g.read_bytes().splitlines()):
                        r["status"]="Reordered rows"
            if table:
                write_rows(cache,table)
        for r in table:
            if r["status"]=="Different" and Path(r["file"]).name in ("SolverCost.csv","SpoilerEvaluationCost.csv"):
                x,y=rows(before/r["file"]),rows(root/"After"/name/r["file"])
                identity=lambda v:[{k:z for k,z in line.items() if not k.endswith("_us")} for line in v]
                if identity(x)==identity(y):
                    r["status"]="Wall-clock excluded"
                    write_rows(cache,table)
        results.append(dict(suite=name,reference=str(before),files=len(table),**Counter(r["status"] for r in table)))
    save("CrossAircraftRegression",results)
    for label,keys in {"A320":["a320"],"A380":["a380"],"SR22":["sr22"],"Harrier":["harrier"],
                       "AirbusNormalLaw":["fbw","alpha"],"AirbusAutomaticTrim":["trim"],"AirbusFlare":["flare"],
                       "AirbusSpoiler":["spoiler"],"A380Aileron":["aileron"],"DisabledAutopilot":["airbus","a320","a380"]}.items():
        save(label+"Regression",[r for r in results if any(k in r["suite"] for k in keys)])


def travel():
    audit=[]
    baselines=[]
    for p in sorted((root/"Run"/"Telemetry").glob("*.csv")):
        with p.open(newline="") as stream:
            data=csv.reader(stream)
            header=next(data)
            limits={"elevator_actual_deg":35,"left_aileron_actual_deg":25,"right_aileron_actual_deg":25,"rudder_actual_deg":25}
            limits.update({k+"_actual_deg":25 for k in ("li","lm","lo","ri","rm","ro") if k+"_actual_deg" in header})
            indices=list(map(header.index,limits))
            last=None
            peak=[0]*len(indices)
            speed=peak.copy()
            demand=0
            steps=0
            if p.stem.endswith(("AutoTrim","Optional","Capture","Manual")):
                angles=[header.index(k+"_deg") for k in ("pitch","bank")]
                ref=None
                window=[]
            else:
                angles=None
            for row in data:
                now=float(row[0])
                actual=[float(row[j]) for j in indices]
                if angles:
                    if now==1: ref=[float(row[j]) for j in angles]
                    if now>=6 and ref:
                        window.append([(float(row[j])-x)**2 for j,x in zip(angles,ref)])
                for i,val in enumerate(actual):
                    peak[i]=max(peak[i],abs(val))
                    if last:
                        speed[i]=max(speed[i],abs(val-last[i])/(now-previous))
                last,previous=actual,now
                steps+=1
            for (k,limit),x,v in zip(limits.items(),peak,speed):
                audit.append(dict(test=p.stem,surface=k,samples=steps,max_abs_deg=x,travel_limit_deg=limit,
                                  peak_degps=v,within_travel=x<=limit+.0001,within_rate=v<=80.001))
            if angles and window:
                baselines.append(dict(test=p.stem,**{key:sqrt(mean(series)) for key,series in zip(("pitch_rms","bank_rms"),zip(*window))}))
    save("ActuatorTravel",audit)
    save("MatchedAttitude",baselines)


def runtime():
    import subprocess
    frames,paint,visual,replay,video=[],[],[],[],[]
    for folder in sorted(root.glob("A3*Final")):
        name=folder.name
        visual.extend(dict(run=name,**r) for r in rows(folder/"VisualVerification.csv"))
        replay.extend(dict(run=name,**r) for r in rows(folder/"ReplayCompatibility.csv"))
        for f in sorted(folder.glob("Frames_*.csv")):
            condition=f.stem[7:]
            frames.append(dict(run=name,condition=condition,**frame_statistics(f)))
            x=[float(r["pfd_paint_ms"]) for r in rows(f) if r["row"]=="frame" and float(r["pfd_paint_ms"] or 0)>0]
            if x: paint.append(dict(run=name,condition=condition,unit="ms",**percentiles(x)))
        for f in sorted(folder.glob("*.mp4")):
            rc=subprocess.run(["ffmpeg","-v","error","-xerror","-i",str(f),"-map","0:v:0","-f","null","-"]).returncode
            subprocess.run(["ffmpeg","-v","error","-y","-i",str(f),"-frames:v","1",str(f)+".png"],check=True)
            video.append(dict(run=name,video=f.name,size=f.stat().st_size,decode="PASS" if not rc else "FAIL"))
    save("VisualVerification",visual)
    save("ReplayCompatibility",replay)
    save("ReplayIsolationNumericalRegression",[r for r in visual if "seek" in r["test"] or "replay" in r["test"]])
    save("VideoVerification",video)
    save("FramePerformanceComparison",frames)
    save("InstrumentPerformanceComparison",paint)
    times=defaultdict(list)
    for r in rows(root/"Metrics"/"GuidancePerformance.csv"):
        times[r["aircraft"],r["operation"]].append(float(r["mean_us"]))
    save("KernelPerformance",[dict(aircraft=k,operation=op,unit="us",**percentiles(v)) for (k,op),v in times.items()])


def package():
    full=set()
    for p in root.rglob("*"):
        if not p.is_file() or p.name.endswith("Manifest.json") or p.name=="Verification.json":
            continue
        part=p.relative_to(root).parts[0]
        if part in ("Before","After","Repeat"):
            if p.suffix in (".log",".err") and p.parent==root/part:
                full.add(p)
            continue
        full.add(p)
    review={p for p in full if p.parent==root or p.parent.name in ("Metrics","Comparisons")
            or (p.parent.name.endswith("Final") and p.suffix!=".mp4")
            or (p.parent.name=="Run" and p.name=="Cases.csv")
            or (p.parent.name=="Telemetry" and p.suffix==".csv" and "BASE_C" in p.name and
                p.stem.endswith(("Protection","Cycle","Combined60","Mouse1","Axis1","TrimOverride","LawLoss","Optional")))}
    checks=[]
    for suffix,selected,manifest in (("",full,"ArchiveManifest.json"),("_Review",review,"ReviewManifest.json")):
        check=archive(root,root.parent/(root.name+suffix+".zip"),selected,full,manifest)
        checks.append(check)
        print(check,flush=True)
    (root/"Verification.json").write_text(json.dumps(checks,indent=2))


if __name__=="__main__":
    for action in sys.argv[2:] or ["numerical","travel","regress","runtime","package"]:
        {"numerical":numerical,"travel":travel,"regress":regress,"runtime":runtime,"package":package}[action]()
