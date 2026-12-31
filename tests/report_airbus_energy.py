"""Run with the Stage 3B evidence folder and action (analyse/check/runtime/package)."""
from collections import Counter
from statistics import mean
import math
import sys

import report_airbus_autothrust as at
from report_airbus_autopilot import root, save
from report_harrier_stage6 import rows, archive, comparison

old = root.parent / "AirbusAutothrustStage3_20261230_214944_960"


def summarize(folder, case, data=None):
    name = case["test"]
    if data is None:
        data = rows(root / folder / "Telemetry" / (name + ".csv"))
    if not data:
        return dict(run=folder, **case)
    records = [r for r in data if float(r["seconds"]) >= 2]
    if not records:
        return dict(run=folder, **case)
    end = records[-1]
    tail = [r for r in records if float(r["seconds"]) > float(end["seconds"])-10]
    def values(k, group=records):
        return [float(r[k]) for r in group]
    def duration(predicate):
        return sum(float(b["seconds"])-float(a["seconds"]) for a,b in zip(records,records[1:]) if predicate(b))
    def rms(errors):
        return math.sqrt(mean(x*x for x in errors))
    def TV(x):
        return sum(abs(a-b) for a,b in zip(x,x[1:]))
    def margin(r):
        return float(r["cas_kt"])-float(r["vls_kt"])
    def safe(r):
        return margin(r)>0 and float(r["alpha_deg"])<float(r["alpha_prot_deg"])
    off = next((b for a,b in zip(data,data[1:]) if a["ap_active"]=="1" and b["ap_active"]=="0"),{})
    commands = values("effective_pct")
    reversals=[]
    pivot=origin=commands[0]
    direction=0
    for cmd in commands:
        if abs(cmd-pivot)>=.5:
            sign=1 if cmd>pivot else -1
            if direction and sign!=direction:
                reversals.append(abs(pivot-origin))
                origin=pivot
            direction=sign
            pivot=cmd
    alpha = values("alpha_deg")
    errors=[float(r["at_target_kt"])-float(r["cas_kt"]) for r in records if r["at_mode"] in ("SPD","MACH")]
    alt=values("altitude_m")
    energy=[float(r["kinetic_Jkg"])+float(r["potential_Jkg"]) for r in records]
    last_unsafe=max((i for i,r in enumerate(records) if not safe(r)), default=-1)
    recovery = records[last_unsafe+1]["seconds"] if last_unsafe>=0 and all(map(safe,tail)) else ""
    return dict(run=folder, **case, min_cas=min(values("cas_kt")), final_cas=end["cas_kt"],
        min_margin=min(map(margin,records)), alpha_max=max(alpha), pitch_max=max(values("pitch_deg")),
        prot_s=duration(lambda r:float(r["alpha_deg"])>=float(r["alpha_prot_deg"])),
        max_alpha_s=duration(lambda r:float(r["alpha_deg"])>=float(r["alpha_max_deg"])),
        last_safe_entry_s=recovery, safe_last10=all(map(safe,tail)),
        high_s=duration(lambda r:r["high"]=="1"), idle_s=duration(lambda r:r["low"]=="1"),
        deficit_s=duration(lambda r:r["energy_state"]=="1"), excess_s=duration(lambda r:r["energy_state"]=="-1"),
        limited_s=duration(lambda r:r["vs_limited"]=="1"), final_vs=end["vertical_mps"],
        selected_vs=end["selected_vs_mps"], effective_vs=end["vs_ref_mps"],
        max_alt_excursion=max(abs(x-float(data[0]["altitude_m"])) for x in alt),
        alt_min=min(alt),alt_max=max(alt),alt_final=alt[-1], ap_end=end["ap_active"], at_end=end["at_mode"],
        withdrawal_s=off.get("seconds"), withdrawal_reason=off.get("ap_reason"), q_at_exit=off.get("sensor_q_Pa"),
        alpha_valid_exit=off.get("alpha_valid"), at_on_exit=off.get("at_mode"),
        vs_rms=rms(float(r["vertical_mps"])-float(r["vs_ref_mps"]) for r in records),
        bounded_s=duration(lambda r:r["bounded"]=="1"), selected=end["at_selected"], target=end["at_target_kt"],
        effective_rms10=rms(float(r["at_target_kt"])-float(r["cas_kt"]) for r in tail) if end["at_mode"] in ("SPD","MACH") else "",
        selected_rms10=rms(float(r["at_selected"])-float(r["mach" if end["at_mode"]=="MACH" else "cas_kt"]) for r in tail) if end["at_mode"] in ("SPD","MACH") else "",
        effective_peak=max(map(abs,errors),default=""), effective_rms=rms(errors) if errors else "",
        throttle_TV=TV(commands), reversals=len(reversals), max_reversal_pp=max(reversals,default=0),
        rate_s=sum(float(b["seconds"])-float(a["seconds"]) for a,b in zip(records,records[1:]) if
            abs(float(b["effective_pct"])-float(a["effective_pct"])) >= (13.99 if name.startswith("A320") else 10.99)*(float(b["seconds"])-float(a["seconds"]))),
        n1_TV=TV(values("engine_1_N1_pct")), final_n1=end["engine_1_N1_pct"], final_i=end["i_pp"],
        thrust_mean=mean(values("thrust_N")), thrust_max=max(values("thrust_N")), available_final=end["available_N"],
        final_thrust=end["thrust_N"], specific_range=max(energy)-min(energy), final_alpha=end["alpha_deg"],
        finite=all(math.isfinite(x) for k in ("pitch_deg","cas_kt","nz_demand","effective_pct","i_pp","relief_mps","Mx_Nm") for x in values(k)))


def analyse():
    # Reuse candidate summaries only when their complete raw trace has
    # the same digest. Retain the candidate's results for independent review.
    from report_harrier_stage6 import digest
    first=root/"Preliminary"
    prior={}
    prior_ratings={}
    unchanged=set()
    if (first/"TrackingAssessment.csv").exists() and (first/"Run").is_dir():
        prior={(r["run"],r["test"]):r for r in rows(first/"Stage3BResults.csv")}
        prior_ratings={r["test"]:r for r in rows(first/"TrackingAssessment.csv")}
    cache=[]
    results=[]
    for folder in ["ControlB","SmoothFinal","BankB","Run"]:
        for case in rows(root/folder/"Cases.csv"):
            name=case["test"]
            match=(folder,name) in prior
            if match and folder=="Run":
                path="Telemetry/"+name+".csv"
                match=digest(first/folder/path)==digest(root/folder/path)
                if match:
                    unchanged.add(name)
                cache.append(dict(test=name,identical_to_wider_gate=match))
            result=prior[folder,name] if match else summarize(folder,case)
            results.append(result)
        print(folder,len(results),flush=True)
    save("PressureGateComparison",cache)
    save("Stage3BResults", results)
    for title,pattern in {
        "LowEnergyRecoveryTests":"Tail|Low|Gust|Alone", "A320TailwindBeforeAfter":"A320_BASE_C_Normal_Tail$",
        "HeavyA380ThrustLimitedTests":"A380_BASE_B", "InsufficientThrustTests":"Climb|Higher|Increase|MachUp",
        "IdleDescentTests":"IdleDescent", "TurbulenceBeforeAfter":"Turbulence|Rough|Seed",
        "ConfigurationTransitionTests":"Retract|Extend|Gear", "TurnAltitudeComparison":"Turn$",
        "TurnFeedforwardTests":"BASE_[AB]_Normal_Turn$", "ManualTakeoverTests":"Disconnect|Take|ManualTrim|LawLoss",
        "VerticalGuidanceTests":"Climb|Higher|Reverse|Descend|IdleDescent|Capture",
        "TimestepConvergence":"(Tail|Rough|Turbulence|Turn|MaxClimb|TakePower|Capture|Gust)(30|60|120|240)?$",
        "ManualNormalLawHandoverTests":"Alone|DisconnectAP|Tail|Takeover",
        "HeavyA320ApproachRegression":"A320_BASE_D_Normal_(Turn|Hold|Climb)$"
    }.items():
        save(title,[r for r in results if at.re.search(pattern,r["test"])])
    for title,key in (("ExcessEnergyTests","excess_s"),("EnergyManagementTests","limited_s"),
                      ("AutopilotWithdrawalTests","withdrawal_s"),("AlphaProtectionTests","prot_s"),
                      ("SpeedEnvelopeLimitingTests","bounded_s")):
        save(title,[r for r in results if r.get(key) not in ("",None,"0",0,"0.0")])
    events=[r for r in rows(first/"Transitions.csv") if r["test"] in unchanged] if unchanged else []
    ratings=[prior_ratings[c["test"]] if c["test"] in unchanged else at.evaluate(c,events) for c in rows(root/"Run"/"Cases.csv")]
    save("TrackingAssessment",ratings)
    save("Transitions",events)
    save("ThrottleHuntingMetrics",[r for r in ratings if "hunting" in r])
    print(Counter(r["outcome"] for r in ratings))
    pitch=[]
    for folder in ("ControlB","Run"):
        for p in sorted((root/folder/"Telemetry").glob("*.csv")):
            if not p.stem.endswith(("_Tail","_TailNoTrim","_TrimOff","_ResponseUp","_ResponseDown","_ManualTrim","_Turn","_MaxClimb","_IdleDescent")): continue
            previous=None
            for r in rows(p):
                t=float(r["seconds"])
                if previous and t>float(previous["seconds"]):
                    acceleration=(float(r["q_degps"])-float(previous["q_degps"]))/(t-float(previous["seconds"]))
                else: acceleration=""
                previous=r
                if abs(t-round(t))>1e-6 and not p.stem.endswith("_Tail"): continue
                item=dict(run=folder,test=p.stem,qdot_degps2=acceleration)
                for k in ("seconds cas_kt vls_kt alpha_deg pitch_deg q_degps vertical_mps engine1_Mx engine2_Mx engine3_Mx engine4_Mx wing_Mx tail_Mx other_Mx Mx_Nm thrust_N prop_along_N aero_along_N available_N wing_lift_N wing_drag_N tail_y_N stabiliser_deg elevator_target_deg elevator_actual_deg protected_nz nz_measured vs_ref_mps tas_mps mass_kg").split():
                    item[k]=r[k]
                item.update(excess_power_W=(float(r["prop_along_N"])+float(r["aero_along_N"]))*float(r["tas_mps"]),
                            requested_climb_W=float(r["mass_kg"])*9.80665*float(r["vs_ref_mps"]))
                pitch.append(item)
    save("PitchMomentBreakdown",pitch)

def supplement():
    data=rows(root/"Stage3BResults.csv")
    initial={x["test"]:x for x in rows(old/"AutothrustResults.csv")}
    current={x["test"]:x for x in rows(root/"TrackingAssessment.csv")}
    comp=[]
    for name, b in initial.items():
        a=current.get(name,{})
        comp.append(dict(test=name, duration_changed=a.get("seconds")!=b["seconds"],
                         **{prefix+k:e.get(k) for prefix,e in (("previous_",b),("revised_",a))
                            for k in ("seconds","outcome","speed_rms10","alt_final","alt_peak","speed_final",
                                      "min_margin_kt","hunting","high_s","low_s","peak_error","max_alpha_deg")}))
    save("NominalBeforeAfter",comp)
    print("Old",Counter(r['previous_outcome'] for r in comp))
    print("New",Counter(r['revised_outcome'] for r in comp))
    save("ChangedOutcomes",[r for r in comp if r["previous_outcome"]!=r["revised_outcome"]])
    events=[]
    for run in ("ControlB","Run"):
        name="A320_BASE_C_Normal_Tail"
        z=rows(root/run/"Telemetry"/(name+".csv"))
        active=[r for r in z if float(r["seconds"])>=2]
        for label,condition in [
            ("path active",lambda r:r["ap_active"]=="1"),
            ("relief begins",lambda r:r["vs_limited"]=="1"),
            ("q below 1800",lambda r:r["ap_q_ok"]=="0"),
            ("withdrawal",lambda r:r["ap_active"]=="0"),
            ("below VLS",lambda r:float(r["cas_kt"])<float(r["vls_kt"])),
            ("protection blend",lambda r:float(r["alpha_weight"])>0),
            ("above alpha prot",lambda r:float(r["alpha_deg"])>=float(r["alpha_prot_deg"])),
            ("above alpha max",lambda r:float(r["alpha_deg"])>=float(r["alpha_max_deg"])),
            ("pitch I stop",lambda r:float(r["pitch_I"])>=8),
            ("maximum command",lambda r:r["high"]=="1")]:
            match=next((r for r in active if condition(r)),{})
            events.append(dict(run=run,event=label,observed=bool(match),**match))
    save("FirstEvents",events)
    # Derive steady flight idle from actual rated thrust and the production fan-work map.
    limits=[]
    for run in ("ControlB","Run"):
        for path in sorted((root/run/"Telemetry").glob("*.csv")):
            if not path.stem.endswith(("_IdleDescent","_MaxClimb","_Higher","_Tail","_TurnClimb","_Increase","_MachUp","_Climb")): continue
            for r in rows(path):
                if abs(float(r["seconds"])-round(float(r["seconds"])))>1e-6: continue
                wide=path.name.startswith("A380")
                idle,flight,rating,limit,n,floor=(20,29,96,97.2,2.45,.022) if wide else (22,30,100,104,2.3,.025)
                mach=float(r["mach"])
                tas=float(r["tas_mps"])
                if mach<=0: continue
                T=(tas/mach)**2/(1.4*287.05)
                rated=max(80,min(limit,rating*math.sqrt(T*(1+.2*mach*mach)/288.15)))
                maximum=float(r["available_N"])
                minimum=maximum*(floor+(1-floor)*(flight**n-idle**n)/(rated**n-idle**n))
                alignment=float(r["prop_along_N"])/max(1,float(r["thrust_N"]))
                demand=float(r["mass_kg"])*9.80665*float(r["selected_vs_mps"])
                limits.append(dict(run=run,test=path.stem,seconds=r["seconds"],available_N=maximum,
                    actual_N=r["thrust_N"],flight_idle_estimate_N=minimum,selected_vs_potential_W=demand,
                    max_excess_estimate_W=(maximum*alignment+float(r["aero_along_N"]))*tas,
                    idle_excess_estimate_W=(minimum*alignment+float(r["aero_along_N"]))*tas,
                    deficit=r["energy_state"],cas_kt=r["cas_kt"],vls=r["vls_kt"],mach=mach,
                    thrust_along=r["prop_along_N"],aero_along=r["aero_along_N"],relief=r["relief_mps"]))
    save("EnergyAssessment",limits)
    pairs=[]
    for r in data:
        match=at.re.search(r"(Tail|Turn|Rough|MaxClimb|Gust|Capture|TakePower)(30|60|120|240)$",r["test"])
        if not match: continue
        key=match[1]
        ref=r["test"][:match.start()]+dict(Tail="Tail",Turn="Turn",Rough="Turbulence",MaxClimb="MaxClimb").get(key,key+"60")
        other=next((x for x in data if x["run"]==r["run"] and x["test"]==ref),None)
        if not other: continue
        diff=dict(run=r["run"],test=r["test"],baseline=ref,hz=match[2])
        for k in ("min_cas","min_margin","alpha_max","pitch_max","max_alt_excursion","final_cas","limited_s","final_i",
                  "final_n1","high_s","throttle_TV","withdrawal_s"):
            diff[k+"_delta"]=float(r[k])-float(other[k]) if r[k] and other[k] else ""
        diff["same_end_state"]=all(r[k]==other[k] for k in ("status","ap_end","at_end","safe_last10"))
        pairs.append(diff)
    save("TimestepDifferences",pairs)

def regression():
    inventory=[]
    for title,source,target in [
            ("Stage1Regression",at.guidance.baseline/"Run","Stage1"),
            ("Stage2Regression",at.old/"Run","Stage2"),
            ("Stage3DisabledRegression",old/"Run","Exact"),
            ("CrossAircraftRegression",old/"After","After"),
            ("PhaseComparison",old/"Phases","PhasesFinal")]:
        check=comparison(source,root/target)
        if target=="After":
            for r in check:
                if r["status"]=="Different" and r["file"].endswith(("SolverCost.csv","SpoilerEvaluationCost.csv")):
                    def static(folder):
                        return [{k:v for k,v in x.items() if not k.endswith("_us")} for x in rows(folder/r["file"])]
                    if static(source)==static(root/target):
                        r["status"]="Timing excluded, remaining fields identical"
        if target=="Disabled":
            import hashlib
            for record in check:
                if record["status"]!="Different" or not record["file"].endswith("BASE_C_Normal_Tail.csv"):
                    continue
                raw=(root/target/record["file"]).read_bytes().splitlines(True)
                # One header, frames 0..240, then every sixth frame as in Stage 3.
                common=b"".join(raw[:242]+raw[247::6])
                record["aligned_sha256"]=hashlib.sha256(common).hexdigest()
                if record["aligned_sha256"]==record["before_sha256"]:
                    record["status"]="Identical at all archived timestamps"
        print(title,Counter(r["status"] for r in check))
        save(title,check)
    for key in ("Run","Phases","ControlB","SmoothFinal","BankB"):
        rr=comparison(root/key,root/("Repeat" if key=="Run" else key+"Repeat"))
        inventory.extend(dict(suite=key,**r) for r in rr)
    print("Repeat",Counter(r["status"] for r in inventory))
    save("DeterminismComparison",inventory)
    save("GroundAndFlareRegression",rows(root/"Phases"/"PhaseSummary.csv"))


def performance():
    from collections import defaultdict
    from report_airbus_autopilot import percentiles
    at.performance()
    result=[]
    for folder,output in (("Perf","PerformanceComparison"),("PerfBefore","BeforePerformance")):
        grouped=defaultdict(list)
        for r in rows(root/folder/"StepPerformance.csv"):
            if float(r["t_s"])>=4:
                grouped[r["test"][:4],"Step "+r["test"].split("_Normal_")[1].split("_")[0]].append(float(r["physics_us"]))
        for r in rows(root/folder/"Kernel.csv"):
            grouped[r["aircraft"],"Kernel "+r["operation"]].append(float(r["us"]))
        result=[dict(aircraft=a,operation=b,unit="us",**percentiles(v)) for (a,b),v in grouped.items()]
        save(output,result)


def package():
    import json
    full=set()
    for p in root.rglob("*"):
        if not p.is_file() or p.name.endswith("Manifest.json") or p.name=="Verification.json":
            continue
        top=p.relative_to(root).parts[0]
        if top in ("Filter","Original","Trial","SmoothB") and p.parent.name=="Telemetry" and p.suffix==".csv":
            from report_harrier_stage6 import digest
            if any((root/g/"Telemetry"/p.name).is_file() and digest(p)==digest(root/g/"Telemetry"/p.name) for g in ("Run","ControlB","SmoothFinal")):
                continue
        if top=="Preliminary" and "Repeat" in p.relative_to(root).parts:
            continue
        if top=="Preliminary" and p.parent.name=="Telemetry":
            from report_harrier_stage6 import digest
            current=root/"Run"/"Telemetry"/p.name
            if current.exists() and digest(p)==digest(current):
                continue
        if top=="Disabled" and p.name.endswith("BASE_C_Normal_Tail.csv"):
            full.add(p)
        if top in ("Before","Stage1","Stage2","Exact","Disabled","After","PhasesFinal") or top.endswith("Repeat"):
            if p.suffix not in (".log",".err",".exit"): continue
        if top in ("Control","Smooth","Initial") and p.suffix==".csv": continue
        if top in ("Original","Trial","Filter") and p.parent.name=="Telemetry" and not any(
                t in p.name for t in ("Tail","Turbulence","Seed","MaxClimb","IdleDescent","BASE_D_Normal_Hold","BASE_D_Normal_Climb","BASE_D_Normal_Turn")): continue
        full.add(p)
    # Keep canonical final traces and map exact candidate duplicates to them.
    from report_harrier_stage6 import digest
    aliases=[]
    canonical={}
    for p in sorted(full,key=lambda path:(path.relative_to(root).parts[0]!="Run",path)):
        if p.parent.name!="Telemetry" or p.suffix!=".csv":
            continue
        fingerprint=digest(p)
        if fingerprint in canonical:
            aliases.append(dict(duplicate=p.relative_to(root).as_posix(),
                canonical=canonical[fingerprint],sha256=fingerprint))
            full.remove(p)
        else:
            canonical[fingerprint]=p.relative_to(root).as_posix()
    if aliases:
        save("TraceAliases",aliases)
        full.add(root/"TraceAliases.csv")
    review=set()
    for p in full:
        part=p.relative_to(root).parts[0]
        if p.parent==root and p.suffix in (".md",".csv",".txt"): review.add(p)
        if part in ("ControlB","Run","BankB","SmoothFinal") and p.suffix==".csv":
            if p.parent.name==part or p.stem.endswith(("BASE_C_Normal_Tail","BASE_C_Normal_TailAir",
                "BASE_C_Normal_TailLate","BASE_A_Normal_Turbulence","BASE_A_Normal_Turn",
                "BASE_D_Normal_Hold","BASE_D_Normal_Climb","BASE_B_Normal_MaxClimb",
                "BASE_B_Normal_IdleDescent","REF_CONF2_Normal_Retract","BASE_C_Normal_TailAlone")):
                review.add(p)
        if part.endswith("LXGBRecheckFinal") and (p.suffix.lower()==".bin" or p.name.endswith(("_Heading.png","_Enlarged.png","_Cockpit.mp4.png","_Exterior.mp4.png","F11.png"))):
            review.add(p)
    checks=[]
    for suffix,selected,manifest in [("_Review",review,"ReviewManifest.json"),("",full,"ArchiveManifest.json")]:
        info=archive(root,root.parent/(root.name+suffix+".zip"),selected,full,manifest)
        checks.append(info)
        print(info,flush=True)
    (root/"Verification.json").write_text(json.dumps(checks,indent=2))


if __name__=="__main__":
    tasks={"supplement":supplement,"analyse":analyse,"check":regression,"runtime":at.runtime,"perf":performance,"package":package}
    for task in sys.argv[2:]:
        tasks[task]()
