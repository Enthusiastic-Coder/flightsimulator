"""Analyse a Stage 3 result tree without modifying historical payloads."""
import re
import sys
import json
import math
import subprocess
from statistics import mean
from collections import Counter, defaultdict
from pathlib import Path

import report_airbus_guidance as guidance
from report_airbus_autopilot import root, save, percentiles, frame_statistics
from report_harrier_stage6 import rows, write_rows, archive, comparison

old = root.parent / "AirbusAutopilotStage2_20261230_124208_286"


def compare():
    for title, source, target in (
            ("Stage1Regression", guidance.baseline/"Run", "Stage1"),
            ("Stage2Regression", old/"Run", "Stage2"),
            ("DeterminismComparison", root/"Run", "Repeat")):
        result = comparison(source, root/target)
        save(title,result)
        print(title,Counter(r["status"] for r in result))


def number(r,k):
    return float(r[k])


def evaluate(case,events):
    m,_=guidance.analyse(case)
    name=case["test"]
    scenario=name.split("_Normal_")[-1]
    m.update(scenario=scenario, aircraft=name[:4], path_result=m["outcome"])
    if m["outcome"]=="missing":
        return m
    data=rows(root/"Run"/"Telemetry"/(name+".csv"))
    end=data[-1]
    now=lambda r:number(r,"seconds")
    active=lambda r:r["at_mode"] in ("SPD","MACH")
    elapsed=lambda k:sum(now(b)-now(a) for a,b in zip(data,data[1:]) if b[k]=="1")
    def values(k,rr=data):
        return [number(r,k) for r in rr]
    for k in ("low","high","bounded","frozen"):
        m[k+"_s"]=elapsed(k)
    m.update(end_reason=end["at_reason"],mode=end["at_mode"],min_margin_kt=min(
        number(r,"cas_kt")-number(r,"vls_kt") for r in data if now(r)>1),
        min_alpha_margin_deg=min(number(r,"alpha_prot_deg")-number(r,"alpha_deg") for r in data if now(r)>1),
        final_command=number(end,"effective_pct"),final_n1=number(end,"engine_1_N1_pct"),
        final_cas=number(end,"cas_kt"),delta_energy_Jkg=sum(number(end,k)-number(data[0],k)
        for k in ("kinetic_Jkg","potential_Jkg")),max_link_error=max(
        abs(number(r,k)-number(r,"engine_1_throttle_pct")) for r in data for k in r if k.endswith("_throttle_pct")),
        delta_thrust_N=max(values("thrust_N"))-number(data[0],"thrust_N"),
        max_command=max(values("effective_pct")),min_command=min(values("effective_pct")))
    for key in ("elevator_actual_deg","left_aileron_actual_deg","right_aileron_actual_deg","rudder_actual_deg","stabiliser_deg"):
        m[key+"_peak"]=max(map(abs,values(key)))
        m[key+"_rate"]=max(abs(number(b,key)-number(a,key))/(now(b)-now(a)) for a,b in zip(data,data[1:]))
    for a,b in zip(data,data[1:]):
        if any(a[k]!=b[k] for k in ("at_mode","at_selected","at_reason","ap_active","vertical")):
            events.append(dict(test=name,seconds=now(b),before=a["at_mode"],after=b["at_mode"],
                reason=b["at_reason"],ap=b["ap_active"],path=b["vertical"],target=b["at_selected"],
                previous=a["effective_pct"],command=b["effective_pct"],dt=now(b)-now(a),
                delta=number(b,"effective_pct")-number(a,"effective_pct"),n1=b["engine_1_N1_pct"]))
    selected=[r for r in data if active(r)]
    m["outcome"]="diagnostic"
    if not selected:
        if not scenario.startswith(("Response","Fixed")): m["outcome"]="inhibited"
        return m
    m["disconnect_s"]=next((now(r) for r in data if now(r)>now(selected[0]) and not active(r)),"")
    last=selected[-1]
    window=[]
    for r in reversed(selected):
        if (r["at_mode"],r["at_selected"])!=(last["at_mode"],last["at_selected"]): break
        window.append(r)
    window.reverse()
    tail=[r for r in window if now(r)>now(last)-10]
    mach=last["at_mode"]=="MACH"
    error=lambda r:number(r,"at_selected")-number(r,"mach" if mach else "cas_kt")
    rms=lambda v:math.sqrt(mean(x*x for x in v))
    tolerance=.005 if mach else 2
    deviations=[error(r) for r in window]
    breach=[i for i,x in enumerate(deviations) if abs(x)>tolerance]
    index=breach[-1]+1 if breach else 0
    commands=values("effective_pct",tail)
    turns=[]
    prev=commands[0]
    for cmd in commands:
        if abs(cmd-prev)>=.5:
            sign=cmd>prev
            if not turns or turns[-1]!=sign: turns.append(sign)
            prev=cmd
    hunting=max(commands)-min(commands)>5 and len(turns)>=4
    m.update(target=last["at_selected"],units="Mach" if mach else "kt",
        speed_final=error(last),speed_rms10=rms([error(r) for r in tail]),speed_rms=rms(deviations),
        peak_error=max(map(abs,deviations)),overshoot=max(0,max(-math.copysign(1,deviations[0])*x for x in deviations)),
        settled_after_s=now(window[index])-now(window[0]) if index<len(window) else "",
        command_range10=max(commands)-min(commands),hunting=hunting,
        final_vs_error=number(end,"vs_ref_mps")-number(end,"vertical_mps"),
        mean_thrust10=mean(values("thrust_N",tail)),mean_n1_10=mean(values("engine_1_N1_pct",tail)))
    passed=abs(error(last))<=tolerance and m["speed_rms10"]<=tolerance and not hunting
    m["speed_ok"]=passed and active(end) and end["bounded"]=="0"
    if case["status"]!="Completed": m["outcome"]="guard"
    elif scenario.startswith(("Take","LawLoss","ManualTrim","Disconnect")): m["outcome"]="handover"
    elif not active(end): m["outcome"]="withdrawn"
    elif end["bounded"]=="1": m["outcome"]="bounded"
    elif int(end["flags"])&31: m["outcome"]="envelope"
    elif not passed: m["outcome"]="speed miss"
    elif scenario=="Alone": m["outcome"]="speed only"
    elif m["path_result"]!="pass": m["outcome"]="path "+m["path_result"]
    else: m["outcome"]="pass"
    return m

def numerical():
    events=[]
    results=[evaluate(c,events) for c in rows(root/"Run"/"Cases.csv")]
    save("AutothrustResults",results)
    save("ModeTransitionTests",events)
    save("BumplessTransferTests",[e for e in events if e["before"]!=e["after"]])
    print(Counter(r["outcome"] for r in results))
    m=[r for r in results if r["outcome"]!="missing"]
    filters={
        "SelectedSpeed":lambda r:r["mode"]=="SPD",
        "SelectedMach":lambda r:r["scenario"].startswith(("Mach","Transfer")),
        "CruiseSpeed":lambda r:"BASE_A" in r["test"] or "BASE_B" in r["test"],
        "ApproachSpeed":lambda r:r["initial_altitude_m"]<1000,
        "AltitudeCapture":lambda r:r["scenario"].startswith(("Climb","Descend","Profile","Capture","Record")),
        "InsufficientThrust":lambda r:r["high_s"] or r["scenario"]=="MaxClimb",
        "IdleThrustLimit":lambda r:r["low_s"] or r["scenario"]=="IdleDescent",
        "WindDisturbance":lambda r:r["scenario"].startswith(("Gust","Cross","Profile","Head","Tail","Turbulence","Vertical")),
        "ManualTakeover":lambda r:r["scenario"].startswith(("Take","Disconnect","LawLoss")),
        "Saturation":lambda r:r["high_s"] or r["low_s"] or r["bounded_s"],
        "AntiWindup":lambda r:r["frozen_s"],
        "AutomaticTrimIntegration":lambda r:r["scenario"] in ("Hold","Turn","TrimOff","ManualTrim","Increase","Climb"),
        "ProtectionIntegration":lambda r:r["protection_s"] or r["scenario"].startswith(("Gust","MaxClimb","IdleDescent")),
    }
    for key,f in filters.items(): save(key+"Tests",[r for r in m if f(r)])
    times=[]
    for r in m:
        if r["hz"]==60: continue
        ref=next(a for a in m if re.sub(r"\d+$","60",r["test"])==a["test"])
        diff={k:float(r[k])-float(ref[k]) for k in
              ("final_cas","final_n1","final_altitude_m","speed_rms10","final_vertical_mps","high_s","low_s",
               "delta_energy_Jkg","final_command","disconnect_s","speed_final","frozen_s","hold_s") if r.get(k)!="" and ref.get(k)!=""}
        times.append(dict(test=r["test"],hz=r["hz"],outcome=r["outcome"],ref=ref["outcome"],**diff))
    save("TimestepConvergence",times)
    heavy=[dict(r,source="Stage 3") for r in m if "A320_BASE_D" in r["test"] and r["scenario"] in
           ("Hold","Climb","Turn","FixedHold","FixedTurn","FixedClimb")]
    save("HeavyA320ApproachComparison",heavy+[dict(r,source="Stage 2") for r in rows(old/"EnergyAssessment.csv")])
    turns=[dict(r,source="Stage 3") for r in m if "BASE_A_Normal_Turn" in r["test"]]
    save("TurnCompensationTests",turns+[dict(r,source="Stage 2") for r in rows(old/"GuidanceResults.csv") if r["test"].endswith("BASE_A_Normal_Heading")])
    engine=[]
    energy=[]
    for r in m:
        raw=rows(root/"Run"/"Telemetry"/(r["test"]+".csv"))
        if r["scenario"].startswith("Response"):
            before=next(x for x in raw if number(x,"seconds")>=1.9)
            end=raw[-1]
            q=dict(test=r["test"],start=before["effective_pct"],end=end["effective_pct"],
                   mach=before["mach"],alt_m=before["altitude_m"])
            for k in ("engine_1_N1_pct","thrust_N"):
                delta=number(end,k)-number(before,k)
                step=number(end,"effective_pct")-number(before,"effective_pct")
                q["gain_"+k]=delta/step if step else None
                for pct in (63,90):
                    q[k+"_"+str(pct)+"_s"]=next((number(x,"seconds")-2 for x in raw if number(x,"seconds")>=2
                        and delta and (number(x,k)-number(before,k))/delta>=pct/100),None)
            engine.append(q)
        for x in raw:
            t=number(x,"seconds")
            if t<3 or abs(t-round(t))>.001: continue
            speed=number(x,"tas_mps")
            # Diagnostic steady-speed estimate in still air. Body thrust projected on the air path.
            projection=math.cos(math.radians(number(x,"alpha_deg")))*math.cos(math.radians(number(x,"beta_deg")))
            force=projection*number(x,"thrust_N")
            required=force-number(x,"mass_kg")*number(x,"accel_mps2")
            energy.append(dict(test=r["test"],seconds=t,cas=x["cas_kt"],tas=speed,n1=x["engine_1_N1_pct"],
                specific_Jkg=number(x,"kinetic_Jkg")+number(x,"potential_Jkg"),rate_Wkg=x["power_Wkg"],
                current_N=force,estimated_N=required if x["at_mode"] in ("SPD","MACH") else "",
                projected_max_N=projection*number(x,"available_N"),requested_VS=x["vs_ref_mps"],
                vertical=x["vertical_mps"],alpha_margin=number(x,"alpha_prot_deg")-number(x,"alpha_deg")))
    save("EnergyAssessment",energy)
    save("EngineResponseTests",engine)


def runtime():
    visual,replay,video,frame=[],[],[],[]
    for p in sorted(root.glob("A3*/VisualVerification.csv")):
        run=p.parent.name
        visual.extend(dict(run=run,**r) for r in rows(p))
        if not run.endswith("Final"): continue
        replay.extend(dict(run=run,**r) for r in rows(p.parent/"ReplayCompatibility.csv"))
        for f in p.parent.glob("*.mp4"):
            code=subprocess.run(["ffmpeg","-v","error","-xerror","-i",str(f),"-map","0:v:0","-f","null","-"]).returncode
            subprocess.run(["ffmpeg","-v","error","-y","-i",str(f),"-frames:v","1",str(f)+".png"],check=True)
            video.append(dict(run=run,video=f.name,size=f.stat().st_size,decode="PASS" if not code else "FAIL"))
        for f in p.parent.glob("Frames_*.csv"):
            frame.append(dict(run=run,mode=f.stem[7:],**frame_statistics(f)))
    save("RuntimeVerification",visual)
    save("ReplayCompatibility",replay)
    save("VideoVerification",video)
    save("FramePerformanceComparison",frame)
    print(Counter((r["run"],r["result"]) for r in visual),Counter(v["decode"] for v in video))

def performance():
    grouped=defaultdict(list)
    for r in rows(root/"Perf"/"StepPerformance.csv"):
        if float(r["t_s"])>=4:
            grouped[r["test"][:4],r["test"].split("_Normal_")[1].split("_")[0]].append(float(r["physics_us"]))
    for r in rows(root/"Perf"/"Kernel.csv"):
        grouped[r["aircraft"],r["operation"]].append(float(r["us"]))
    save("PerformanceComparison",[dict(aircraft=a,operation=b,unit="us",**percentiles(v)) for (a,b),v in grouped.items()])
    stats=[]
    frames=defaultdict(list)
    for f in sorted(root.glob("*Bench/Matched_*.csv")):
        group=(f.parent.name[:4],f.stem.split("_")[1])
        stats.append(dict(aircraft=group[0],mode=group[1],index=f.stem[-1],**frame_statistics(f)))
        frames[group].extend(r for r in rows(f) if r["row"]=="frame")
    save("MatchedFrameRuns",stats)
    summary=[]
    for (a,b),v in frames.items():
        fps=[r["fps"] for r in stats if r["aircraft"]==a and r["mode"]==b]
        score=dict(aircraft=a,mode=b,runs=len(fps),fps=mean(fps))
        for key in ("interval_ms","physics_wall_ms","pfd_paint_ms","ewd_paint_ms","frame_gpu_ms"):
            vals=[float(r[key]) for r in v if r.get(key) and float(r[key])>0]
            if vals:
                score.update({key+"_"+k:x for k,x in percentiles(vals).items()})
                score[key+"_max"]=max(vals)
        summary.append(score)
    save("MatchedFrameSummary",summary)


def manifest():
    checks=[]
    for p in root.glob("*/Cases.csv"):
        checks.extend(dict(group=p.parent.name,test=r["test"],result=r["status"],detail=r["detail"]) for r in rows(p))
    for phase in rows(root/"Phases"/"PhaseSummary.csv"):
        checks.append(dict(group="Phases",test=phase["test"],result=phase["status"]))
    for f in root.glob("*CTest.log"):
        checks.extend(dict(group=f.stem,test=a,result=b) for a,b in re.findall(
            r"Test +#\d+: FlightSimulator\.(\w+) \.+ +(\S+)",f.read_text()))
    for r in rows(root/"RuntimeVerification.csv"):
        checks.append(dict(group=r["run"],test=r["test"],result=r["result"]))
    for r in rows(root/"CrossAircraftRegression.csv"):
        checks.append(dict(group="regression",test=r["suite"],result=json.dumps(r)))
    for r in rows(root/"AutothrustResults.csv"):
        checks.append(dict(group="classification",test=r["test"],result=r["outcome"]))
    checks.append(dict(group="Build",test="Initial controller integration",result="Failed",detail="Sample name collision and missing explicit A380 playback flag, corrected"))
    checks.append(dict(group="Build",test="RelWithDebInfo",result="Passed"))
    checks.append(dict(group="PrefixCTest",test="NativeRecordingRoundTrip",result="Failed",detail="Test encoded 2 with default discreteMax=1. Fixed fixture to declare max 2."))
    save("TestManifest",checks)
    gate=[dict(test=t,method="controller interface, see CTest",result="PASS") for t in
          ("loaded or not yet airborne","15 m clearance","flare trim hold","unavailable engine","invalid Mach",
           "invalid CAS","Direct","invalid static pressure","no automatic re-engagement after inhibition")]
    if re.search(r"FlightSimulator.AirbusAutothrust \.+ +Passed",(root/"CTest.log").read_text()):
        save("InterlockInterfaceTests",gate)


def supplement():
    for name in ("Devices","Phases"):
        result=comparison(root/name,root/(name+"Repeat"))
        save(name+"RepeatComparison",result)
        print(name,Counter(r["status"] for r in result))
    phase=[]
    for case in rows(root/"Phases"/"PhaseSummary.csv"):
        data=rows(root/"Phases"/"Telemetry"/(case["test"]+".csv"))
        active=[r for r in data if r["at_mode"]=="SPD"]
        phase.append(dict(case,active_samples=len(active),reason=data[-1]["at_reason"],
             first_active=active[0]["seconds"] if active else "",last_active=active[-1]["seconds"] if active else "",
             active_loaded=sum(number(r,"contact_resolved")>0 for r in active),
             active_flare=sum(number(r,"flare_blend")>0 for r in active),
             automatic_return=sum(a["at_mode"]=="DISC" and b["at_mode"]=="SPD" for a,b in zip(data,data[1:]))))
    save("GroundAndFlareInterlockTests",phase)
    extra=[]
    for case in rows(root/"Devices"/"Cases.csv"):
        result,_=guidance.analyse(case,"Devices")
        data=rows(root/"Devices"/"Telemetry"/(case["test"]+".csv"))
        tail=[r for r in data if number(r,"seconds")>number(data[-1],"seconds")-10]
        errs=[number(r,"at_selected")-number(r,"cas_kt") for r in tail]
        extra.append(dict(result,end=data[-1]["at_mode"],bounded=data[-1]["bounded"],
                          final_kt=errs[-1],rms10_kt=guidance.rms(errs),
                          command_range=max(number(r,"effective_pct") for r in tail)-min(number(r,"effective_pct") for r in tail)))
    save("ConfigurationFollowup",extra)


def package():
    full=set()
    for p in root.rglob("*"):
        if not p.is_file() or p.name.endswith("Manifest.json") or p.name=="Verification.json": continue
        part=p.relative_to(root).parts[0]
        if part in ("Before","Stage1","Stage2","Repeat","After","PhasesRepeat","DevicesRepeat") and p.suffix not in (".log",".err",".exit"): continue
        full.add(p)
    review={p for p in full if p.parent==root or p.parent.name in ("Comparisons","Run","Perf")
            or (p.parent.parent.name=="Phases" and p.stem.endswith(("42800_Bounce_On","500000_Landing_On")))
            or (p.parent.name.endswith("Final") and p.suffix!=".mp4")
            or (p.parent.parent.name=="Run" and p.suffix==".csv" and
                (p.stem.endswith(("BASE_D_Normal_Hold","BASE_D_Normal_Turn","BASE_D_Normal_Climb","BASE_C_Normal_Gust60",
                                  "BASE_C_Normal_ManualTrim","BASE_C_Normal_Tail","BASE_D_Normal_Retract","BASE_D_Normal_FixedHold","BASE_A_Normal_TakePower60"))
                 or ("BASE_A" in p.name and p.stem.endswith(("Increase","Turn","Transfer","Climb","IdleDescent",
                    "MaxClimb","MachDown","TrimOff","Turbulence")))))}
    checks=[]
    for suffix,selected,manifest_name in (("_Review",review,"ReviewManifest.json"),("",full,"ArchiveManifest.json")):
        check=archive(root,root.parent/(root.name+suffix+".zip"),selected,full,manifest_name)
        checks.append(check)
        print(check,flush=True)
    (root/"Verification.json").write_text(json.dumps(checks,indent=2))


if __name__=="__main__":
    for action in sys.argv[2:] or ["compare","numerical","cross","runtime","performance","supplement","manifest","package"]:
        {"compare":compare,"numerical":numerical,"cross":guidance.regression,
         "runtime":runtime,"performance":performance,"manifest":manifest,"supplement":supplement,"package":package}[action]()
