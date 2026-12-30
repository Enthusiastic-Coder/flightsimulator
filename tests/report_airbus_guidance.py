"""Summarise production guidance traces and compare them with Stage 1 evidence."""
import sys
import re
import math
import json
from pathlib import Path
from statistics import mean
from collections import Counter, defaultdict

import report_airbus_autopilot as stage1
from report_harrier_stage6 import archive, comparison, rows, write_rows

root=stage1.root
baseline=root.parent/"AirbusAutopilotStage1_20261230_120756_319"
save=stage1.save


def rms(x):
    return math.sqrt(mean(v*v for v in x)) if x else None


def analyse(c,folder="Run"):
    name=c["test"]
    raw=root/folder/"Telemetry"/(name+".csv")
    if not raw.exists():
        return dict(c,outcome="missing"),[]
    z=rows(raw)
    hz=round(1/float(z[1]["seconds"]))
    m=dict(c,hz=hz,reason=z[-1]["ap_reason"],final_active=z[-1]["ap_active"])
    events=[]
    steps=list(zip(z,z[1:]))
    for a,b in steps:
        if any(a[k]!=b[k] for k in ("ap_state","ap_reason","lateral","vertical","armed","direction_deg","target_alt_m","selected_vs_mps")):
            events.append(dict(test=name,**{k:b[k] for k in ("seconds","ap_state","ap_reason","lateral","vertical","armed",
                         "direction_deg","target_alt_m","selected_vs_mps","bank_deg","pitch_deg","altitude_m","vertical_mps",
                         "ap_bank_deg","ap_delta_g","protected_nz","manual_override","flags")},
                         **{"delta_"+k:float(b[k])-float(a[k]) for k in ("ap_bank_deg","ap_delta_g","roll_demand_degps","nz_demand",
                                                                     "elevator_actual_deg","left_aileron_actual_deg","stabiliser_deg")}))
    g=[r for r in z if r["ap_active"]=="1" and float(r["seconds"])>=3]
    def col(k,seq=z):
        return [float(r[k]) for r in seq]
    for k in ("tas_mps","thrust_N","engine_1_N1_pct","engine_1_throttle_pct","pitch_deg","stabiliser_deg",
              "vertical_mps","altitude_m","nz_demand","protected_nz","alpha_deg"):
        x=col(k)
        m.update({"initial_"+k:x[0],"final_"+k:x[-1],"min_"+k:min(x),"max_"+k:max(x)})
    m["peak_bank_deg"]=max(map(abs,col("bank_deg")))
    m["mean_abs_elevator_last5_deg"]=mean(abs(float(r["elevator_actual_deg"])) for r in z if float(r["seconds"])>=float(z[-1]["seconds"])-5)
    m["pilot_change_pp"]=m["max_engine_1_throttle_pct"]-m["min_engine_1_throttle_pct"]
    m["max_throttle_range_after_step_pp"]=max(max(y)-min(y) for k in z[0] if k.endswith("_throttle_pct")
        for y in [col(k,[r for r in z if float(r["seconds"])>2.1]) or [0]])
    for key,mask in (("protection",15),("actuator",96),("advisory",16)):
        m[key+"_s"]=sum(float(b["seconds"])-float(a["seconds"]) for a,b in steps if int(b["flags"])&mask)
    for key in ("lat_limit","vert_limit","ap_limited","armed"):
        m[key+"_s"]=sum(float(b["seconds"])-float(a["seconds"]) for a,b in steps if float(b[key]))
    for key in ("ap_bank_deg","ap_delta_g"):
        delta=[(abs(float(b[key])-float(a[key])),float(b["seconds"])-float(a["seconds"])) for a,b in steps
               if float(a["seconds"])>=2.95 and b["ap_active"]=="1" and a["ap_active"]=="1"]
        m["max_slew_"+key]=max((v/t for v,t in delta),default=0)
        m["effort_"+key]=sum(abs(float(b[key]))*(float(b["seconds"])-float(a["seconds"])) for a,b in steps)
    m["override_s"]=next((r["seconds"] for r in z if r["manual_override"]=="1"),"")
    m["capture_s"]=next((r["seconds"] for r in g if r["vertical"]=="ALT*"),"")
    m["hold_s"]=next((r["seconds"] for r in g if r["vertical"]=="ALT"),"")
    m["outcome"]="unavailable"
    if not g:
        return m,events
    end=g[-1]
    m.update({"last_"+k:end[k] for k in ("heading_true","track_true","lateral","vertical","direction_deg","target_alt_m","selected_vs_mps","vs_ref_mps","vs_mps","seconds")})
    # Restrict settling and overshoot to the final target segment.
    lat_start=vert_start=0
    for i,(a,b) in enumerate(zip(g,g[1:]),1):
        if a["lateral"]!=b["lateral"] or a["direction_deg"]!=b["direction_deg"]: lat_start=i
        if a["target_alt_m"]!=b["target_alt_m"] or a["selected_vs_mps"]!=b["selected_vs_mps"]: vert_start=i
    tail=lambda seq:[r for r in seq if float(r["seconds"])>float(end["seconds"])-10]
    passed=True
    for axis,seq,values,tol in [
        ("lateral",g[lat_start:],lambda r:float(r["error_deg"]),2),
        ("alt",g[vert_start:],lambda r:float(r["target_alt_m"])-float(r["alt_m"]),6),
        ("vs",g[vert_start:],lambda r:float(r["vs_ref_mps"])-float(r["vs_mps"]),.6)]:
        if axis=="lateral" and end["lateral"]=="ATT": continue
        if axis=="alt" and not (end["vertical"].startswith("ALT") or any(r["armed"]=="1" for r in seq)): continue
        if axis=="vs" and end["vertical"]=="ATT": continue
        e=[values(r) for r in seq]
        last=[values(r) for r in tail(seq)]
        m.update({axis+"_final":e[-1],axis+"_rms":rms(e),axis+"_rms10":rms(last),
                  axis+"_peak":max(map(abs,e)),axis+"_overshoot":max(0,max(-math.copysign(1,e[0])*v for v in e))})
        fail=[i for i,x in enumerate(e) if abs(x)>tol]
        idx=fail[-1]+1 if fail else 0
        m[axis+"_settled_s"]=seq[idx]["seconds"] if idx<len(e) else ""
        if axis=="lateral":
            passed &= abs(e[-1])<=2 and rms(last)<=3
        elif axis=="alt":
            passed &= end["vertical"]=="ALT" and abs(e[-1])<=6 and rms(last)<=9 and abs(float(end["vs_mps"]))<=.6
            if any(r["armed"]=="1" or r["vertical"]=="ALT*" for r in seq):
                passed &= bool(m["capture_s"]) and m["alt_overshoot"]<=15
        elif end["vertical"]=="V/S":
            selected=[float(r["selected_vs_mps"])-float(r["vs_mps"]) for r in tail(seq)]
            m["vs_selected_rms10"]=rms(selected)
            passed &= rms(selected)<=.75 and abs(selected[-1])<=.6
    if end["lateral"]=="ATT" and end["lat_reason"]: passed=False
    if int(c['flags'])&15: passed=False
    if c["status"]!="Completed": m["outcome"]="guard"
    elif m["final_active"]!="1": m["outcome"]="released" if m["override_s"] else "withdrawn"
    elif name.endswith("Stage1"): m["outcome"]="attitude comparison"
    elif name.endswith("Change"): m["outcome"]="mode test"
    elif m["protection_s"] or int(end["flags"])&16: m["outcome"]="envelope"
    elif end["vertical"]=="V/S [ALT]" or end["vert_reason"]: m["outcome"]="uncaptured"
    else: m["outcome"]="pass" if passed else "miss"
    return m,events


def regression():
    manifest=[]
    for marker in (root/"After").glob("*.done"):
        suite=marker.stem
        cache=root/"Comparisons"/(suite+".csv")
        cache.parent.mkdir(exist_ok=True)
        if cache.exists():
            results=rows(cache)
        else:
            results=comparison(baseline/"After"/suite,root/"After"/suite)
            for record in results:
                if record["status"]!="Different": continue
                key=Path(record["file"])
                f,g=baseline/"After"/suite/key,root/"After"/suite/key
                if key.name in ("SolverCost.csv","SpoilerEvaluationCost.csv"):
                    identity=lambda path:[{k:v for k,v in r.items() if not k.endswith("_us")} for r in rows(path)]
                    if identity(f)==identity(g): record["status"]="Wall-clock excluded"
                elif f.stat().st_size==g.stat().st_size and sorted(f.read_bytes().splitlines())==sorted(g.read_bytes().splitlines()):
                    record["status"]="Reordered"
            write_rows(cache,results)
        manifest.append(dict(suite=suite,**Counter(r["status"] for r in results)))
    save("CrossAircraftRegression",manifest)
    for label,keys in {"A320":["a320"],"A380":["a380"],"SR22":["sr22"],"Harrier":["harrier"],
                       "AirbusNormalLaw":["fbw","alpha"],"AirbusAutomaticTrim":["trim"],"AirbusFlare":["flare"],
                       "AirbusSpoiler":["spoiler"],"A380Aileron":["aileron"],"DisabledAutopilot":["airbus","a320","a380"]}.items():
        save(label+"Regression",[r for r in manifest if any(k in r["suite"] for k in keys)])
    if (root/"Stage1"/"Cases.csv").exists():
        save("Stage1AutopilotRegression",comparison(baseline/"Run",root/"Stage1"))


def numerical():
    metrics,events=[],[]
    for c in rows(root/"Run"/"Cases.csv"):
        r,e=analyse(c)
        metrics.append(r)
        events.extend(e)
    for case in metrics:
        if case["test"].endswith("Cancel") and case["outcome"]=="pass":
            case["outcome"]="cancellation"
    save("GuidanceResults",metrics)
    save("ModeTransitionTests",events)
    save("BumplessTransferTests",[r for r in events if float(r["seconds"])<=3 or r["ap_state"]=="AP OFF"])
    save("ReferenceCaptureTests",[r for r in events if r["ap_state"]=="AP CAP" or float(r["seconds"])==3])
    for label,keys in {"HeadingWrap":["SmallLeft","SmallRight","Reverse"],"HeadingHold":["Hold","Banked"],
          "HeadingSelect":["Heading","Small","Large","Reverse","Banked"],"TrackHold":["TrackHold"],
          "TrackSelect":["Track","Headwind","Tailwind"],"AltitudeHold":["Hold","Heading","TrackCross","Disturbance","VerticalWind"],
          "VerticalSpeed":["VS","Cancel","Change","Idle"],"AltitudeCapture":["Climb","Descend","Capture","Retarget","TrackHz","Record"],
          "ManualTakeover":["Release","Takeover"],"AutomaticTrim":["TrimOff","Hold","Climb","Descend"],
          "ProtectionIntegration":["Protection","Idle","OriginalThrust"],"InsufficientThrust":["PowerDown","Idle","OriginalThrust"],
          "WindDisturbance":["Headwind","Tailwind","Wind","Cross","Turbulence","Protection"],
          "SpoilerAllocation":["Linked","NoSpoilers","Heading"]}.items():
        save(label+"Tests",[r for r in metrics if any(k in r["test"] for k in keys)])
    save("CombinedGuidanceTests",[r for r in metrics if r.get("last_lateral")!="ATT" and r.get("last_vertical")!="ATT"])
    save("LateralCaptureTests",[r for r in metrics if r.get("last_lateral")!="ATT"])
    save("LongDurationGuidance",[r for r in metrics if float(r["seconds"])>=120])
    save("ControlSaturationTests",[r for r in metrics if any(r.get(k) for k in ("lat_limit_s","vert_limit_s","actuator_s"))])
    save("ThrottlePreservationTests",[{k:v for k,v in r.items() if k=="test" or "throttle" in k or "pilot_change" in k} for r in metrics])
    timing=[]
    for r in metrics:
        if not re.search(r"(Hz|Takeover|Protection)\d+$",r["test"]): continue
        ref=next(x for x in metrics if x["test"]==r["test"].rstrip("0123456789")+"60")
        record=dict(test=r["test"],outcome=r["outcome"],reference=ref["outcome"])
        for key in ("lateral_final","final_altitude_m","final_vertical_mps","hold_s","capture_s","override_s",
                    "lat_limit_s","vert_limit_s","actuator_s","effort_ap_delta_g","effort_ap_bank_deg","last_seconds"):
            if r.get(key,"")!="" and ref.get(key,"")!="":
                record["delta_"+key]=float(r[key])-float(ref[key])
        timing.append(record)
    save("TimestepConvergence",timing)
    print(Counter(r["outcome"] for r in metrics),flush=True)
    stage1.travel()
    # Compare altitude change relative to selection time, not a difference
    # between the aircraft's initial and target MSL heights.
    matched=[]
    for aircraft in ("A320","A380"):
        for ref in ("A","C"):
            for condition in ("Stage1","Hold"):
                name=f"{aircraft}_BASE_{ref}_Normal_{condition}"
                samples=rows(root/"Run"/"Telemetry"/(name+".csv"))
                segment=[r for r in samples if 3<=float(r["seconds"])<=90]
                delta=[float(r["alt_m"])-float(segment[0]["alt_m"]) for r in segment]
                matched.append(dict(test=name,final_drift_m=delta[-1],peak_m=max(map(abs,delta)),
                                    rms_m=rms(delta),active=segment[-1]["ap_active"]))
    save("MatchedAltitude",matched)
    save("Limitations",[m for m in metrics if m["outcome"] in ("miss","withdrawn","guard","envelope","uncaptured")])


def runtime():
    stage1.runtime()
    samples=defaultdict(list)
    perf="PerfQuiet" if (root/"PerfQuiet"/"StepPerformance.csv").exists() else "Perf"
    for r in rows(root/perf/"StepPerformance.csv"):
        if float(r["t_s"])>=4:
            samples[r["test"][:-1]].append(float(r["physics_us"]))
    for folder in (perf,"Metrics"):
        for f in (root/folder).glob("*Performance.csv"):
            if f.name=="StepPerformance.csv": continue
            for r in rows(f):
                if "batch" in r:
                    samples[(r["aircraft"]+" "+r["operation"])].append(float(r["mean_us"]))
    save("PerformanceComparison",[dict(operation=k,unit="us",**stage1.percentiles(v)) for k,v in samples.items()])
    save("InvalidTrackTests",[dict(aircraft=jet,Hz=hz,speed_mps=.01,invalid_action="ATT",restored_speed_mps=70,
                                   restored_action="remains ATT",evidence="AirbusGuidance assertions 5 and 6")
                               for jet in ("A320","A380") for hz in (30,60,120,240)])


def supplemental():
    if (root/"EnergyRepeat"/"Cases.csv").exists():
        save("EnergyRepeatComparison",comparison(root/"Energy",root/"EnergyRepeat"))
        save("EnergyAssessment",[analyse(c,"Energy")[0] for c in rows(root/"Energy"/"Cases.csv")])
    frame_rows=[]
    for path in sorted(root.glob("*Bench/Matched_*.csv")):
        _,mode,index=path.stem.split("_")
        frame_rows.append(dict(run=path.parent.name,mode=mode,index=index,**stage1.frame_statistics(path)))
    save("MatchedFrameRuns",frame_rows)
    pooled=[]
    for case in sorted(root.glob("*Bench")):
        for mode in ("Manual","Stage1","Lateral","Vertical","Combined"):
            subset=[r for r in frame_rows if r["run"]==case.name and r["mode"]==mode]
            if not subset: continue
            data=[r for path in case.glob(f"Matched_{mode}_*.csv") for r in rows(path) if r["row"]=="frame"]
            group=dict(aircraft=case.name[:4],mode=mode,runs=len(subset),mean_fps=mean(r["fps"] for r in subset))
            for key in ("interval_ms","physics_wall_ms","pfd_paint_ms","frame_gpu_ms","frame_wall_ms","paint_end_to_swapped_ms"):
                values=[float(r[key]) for r in data if r.get(key) and float(r[key])>0]
                if values: group.update({key+"_"+k:v for k,v in stage1.percentiles(values).items()})
            pooled.append(group)
    save("MatchedFrameSummary",pooled)


def manifest():
    records=[dict(group="Stage 2",test=r["test"],status=r["status"],tracking=r["outcome"],detail=r.get("reason"))
             for r in rows(root/"GuidanceResults.csv")]
    for p in root.glob("*/Cases.csv"):
        if p.parent.name!="Run":
            records.extend(dict(group=p.parent.name,test=r["test"],status=r["status"],detail=r["detail"]) for r in rows(p))
    for f in root.glob("*CTest.log"):
        records.extend(dict(group=f.stem,test=name,status=result) for name,result in re.findall(
            r"Test +#\d+: FlightSimulator\.(\w+) \.+ +(\S+)",f.read_text()))
    for path in root.glob("A3*/VisualVerification.csv"):
        records.extend(dict(group=path.parent.name,test=r["test"],status=r["result"]) for r in rows(path))
    for r in rows(root/"CrossAircraftRegression.csv"):
        records.append(dict(group="regression",test=r["suite"],status=(root/"After"/(r["suite"]+".exit")).read_text().strip()))
    for r in rows(root/"VideoVerification.csv"):
        records.append(dict(group="video",test=r["run"]+" "+r["video"],status=r["decode"]))
    save("TestManifest",records)


def package():
    full=set()
    for p in root.rglob("*"):
        if not p.is_file() or p.name.endswith("Manifest.json") or p.name=="Verification.json":
            continue
        part=p.relative_to(root).parts[0]
        if part in ("Baseline","Stage1","Repeat","EnergyRepeat","After") and p.suffix not in (".exit",".err",".log"):
            continue
        full.add(p)
    highlights=("Stage1","Heading","TrackCross","Climb","Descend","Protection60","Takeover60","OriginalThrust","VSReverse","Idle","Retarget")
    review={p for p in full if p.parent==root
            or (p.parent.parent.name=="Energy" and p.stem.endswith(("Hold_13","Hold_22","Climb_25"))) or p.parent.name in ("Metrics","Comparisons") or
            (p.parent.name.endswith("Final") and p.suffix!=".mp4") or
            (p.parent.name in ("Run","Perf","PerfQuiet","Probe","Damped") and p.name!="StepPerformance.csv") or
            (p.parent.parent.name=="Run" and p.suffix==".csv" and
             ((p.stem.split("_")[-1] in highlights and ("BASE_A" in p.name or "BASE_C" in p.name)) or
              "A320_BASE_D_Normal_Hold" in p.name))}
    checks=[]
    for suffix,selected,manifest_file in (("_Review",review,"ReviewManifest.json"),("",full,"ArchiveManifest.json")):
        check=archive(root,root.parent/(root.name+suffix+".zip"),selected,full,manifest_file)
        checks.append(check)
        print(check,flush=True)
    (root/"Verification.json").write_text(json.dumps(checks,indent=2))


if __name__=="__main__":
    for action in sys.argv[2:] or ["numerical","regression","repeat","runtime","supplemental","manifest","package"]:
        if action=="repeat":
            save("DeterminismComparison",comparison(root/"Run",root/"Repeat"))
        else:
            {"numerical":numerical,"regression":regression,"runtime":runtime,
             "supplemental":supplemental,"manifest":manifest,"package":package}[action]()
