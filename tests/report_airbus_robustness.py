"""Stage 3C. Supply the results directory and the action to run."""
from collections import Counter
import sys
import json
from report_airbus_energy import at, root, old, rows, archive, comparison, save, summarize

baseline = root.parent / "AirbusAutothrustStage3B_20261230_223329_669"


def analyse(folder):
    cases = rows(root / folder / "Cases.csv")
    results, events, moments = [], [], []
    for case in cases:
        name = case["test"]
        scenario = name.split("_Normal_")[-1]
        trace = root / folder / "Telemetry" / (name + ".csv")
        if not trace.exists():
            results.append(dict(run=folder, **case))
            continue
        data = rows(trace)
        rec = [r for r in data if float(r["seconds"]) >= 2]
        if not rec:
            results.append(dict(run=folder, **case))
            continue
        m = summarize(folder, case, data)
        end = rec[-1]
        tail = [r for r in rec if float(r["seconds"]) > float(end["seconds"])-10]
        commands = [float(r["effective_pct"]) for r in tail]
        pivot, signs = commands[0], []
        for x in commands:
            if abs(x-pivot) >= .5:
                sign = 1 if x > pivot else -1
                if not signs or signs[-1] != sign:
                    signs.append(sign)
                pivot = x
        valid = [r for r in rec if r["alpha_valid"] == "1"]
        q = min(float(r["sensor_q_Pa"]) for r in rec)
        m.update(scenario=scenario, min_q_Pa=q, q_margin_Pa=q-1800,
                 start_CAS=rec[0]["cas_kt"], start_VLS=rec[0]["vls_kt"],
                 min_alpha_margin=min((float(r["alpha_prot_deg"])-float(r["alpha_deg"]) for r in valid), default=""),
                 final_relief=end["relief_mps"], final_alt_error_m=float(end["altitude_m"])-float(end["target_alt_m"]) if end["ap_active"]=="1" else "",
                 command_range10=max(commands)-min(commands), runs10=len(signs),
                 hunting=max(commands)-min(commands)>5 and len(signs)>=4,
                 min_clearance=min((float(r["terrain_clearance_m"]) for r in rec if float(r["terrain_clearance_m"])>=0),default=""),
                 max_elevator=max(float(r["elevator_actual_deg"]) for r in rec),
                 max_throttle=max(float(r["effective_pct"]) for r in rec),
                 min_throttle=min(float(r["effective_pct"]) for r in rec))
        # No alpha assessment outside the table.
        for key, threshold in [("prot_s","alpha_prot_deg"), ("max_alpha_s","alpha_max_deg")]:
            m[key]=sum(float(v["seconds"])-float(u["seconds"]) for u,v in zip(rec,rec[1:])
                       if v["alpha_valid"]=="1" and float(v["alpha_deg"])>=float(v[threshold]))
        if len(valid)!=len(rec):
            m["last_safe_entry_s"]=""
            m["safe_last10"]="Unavailable" if any(r["alpha_valid"]!="1" for r in tail) else m["safe_last10"]
        results.append(m)
        transitions=0
        for u,v in zip(data,data[1:]):
            if u["ap_active"]!=v["ap_active"] or u["at_mode"]!=v["at_mode"]:
                transitions+=1
                events.append(dict(run=folder,test=name,previous_AP=u["ap_active"],previous_AT=u["at_mode"],**v))
        m["events"]=transitions
        if folder=="Authority" or "Drop" in scenario or scenario in ("Tail","MaxClimb","GustLong","TailWind7"):
            for u,v in zip(rec,rec[1:]):
                t=float(v["seconds"])
                if abs(t-round(t))>.0001 and v["ap_active"]==u["ap_active"] and v["auto_status"]==u["auto_status"]:
                    continue
                dt=t-float(u["seconds"])
                keys="seconds ap_active ap_reason at_mode sensor_q_Pa alpha_valid alpha_deg alpha_prot_deg alpha_max_deg alpha_weight protected_nz nz_measured elevator_target_deg elevator_actual_deg stabiliser_deg auto_status pitch_I pitch_deg q_degps engine1_Mx engine2_Mx engine3_Mx engine4_Mx wing_Mx tail_Mx other_Mx Mx_Nm".split()
                moments.append(dict(run=folder,test=name,**{k:v[k] for k in keys},
                                    **{k+"_per_s":(float(v[k])-float(u[k]))/dt for k in ("q_degps","sensor_q_Pa","alpha_deg")}))
    save(folder+"Summary",results)
    save(folder+"Events",events)
    save(folder+"Moments",moments)
    print(folder,len(results),Counter(r["status"] for r in results),flush=True)


def regression():
    for title, source, target in [
        ("Stage1Regression", at.guidance.baseline/"Run", "Stage1"),
        ("Stage2Regression", at.old/"Run", "Stage2"),
        ("Stage3Regression", old/"Run", "Exact"),
        ("Stage3BDisabledRegression", baseline/"Run", "ExactB"),
        ("CrossAircraftRegression", old/"After", "After"),
        ("GroundAndFlareRegression", old/"Phases", "Phases")]:
        check=comparison(source,root/target)
        for r in check:
            if r["status"]!="Different":
                continue
            def static(folder):
                return [{k:v for k,v in x.items() if not k.endswith("_us")} for x in rows(folder/r["file"])]
            if r["file"].endswith(("SolverCost.csv","SpoilerEvaluationCost.csv")):
                if static(source)==static(root/target):
                    r["status"]="Timing excluded, remaining fields identical"
            elif "Telemetry/" in r["file"]:
                before,after=rows(source/r["file"]),rows(root/target/r["file"])
                if len(before)==len(after):
                    delta={key for a,b in zip(before,after) for key in set(a)|set(b) if a.get(key)!=b.get(key)}
                    r["fields"]=" ".join(sorted(delta))
                    if delta <= {"ap_reason","at_reason"}:
                        r["status"]="Reason text only"
                        r["changes"]=" | ".join(sorted({f"{k}: {a[k]} -> {b[k]}" for a,b in zip(before,after)
                                                         for k in delta if a[k]!=b[k]}))
        print(title,Counter(r["status"] for r in check),flush=True)
        save(title,check)
    inventory=[]
    for key in ("Run","Sensitivity","Attenuation","Phases","Authority"):
        rr=comparison(root/key,root/("Repeat" if key=="Run" else key+"Repeat"))
        inventory.extend(dict(suite=key,**r) for r in rr)
    print(Counter(r["status"] for r in inventory))
    save("DeterminismComparison",inventory)


def nominal():
    # Compare the original Stage 3B fields before adding the new diagnostics.
    # Keep the earlier scoring routine for any changed trajectory.
    from hashlib import sha256
    previous={x["test"]:x for x in rows(baseline/"NominalBeforeAfter.csv")}
    records=[]
    for case in rows(root/"Run/Cases.csv"):
        name=case["test"]
        if name not in previous:
            continue
        prior=previous[name]
        f="Telemetry/"+name+".csv"
        before=(baseline/"Run"/f).read_bytes()
        raw=(root/"Run"/f).read_bytes()
        aligned=b"".join(line.rsplit(b",",5)[0]+b"\n" for line in raw.splitlines())
        # The writer emits platform-native newlines.
        if b"\r\n" in before: aligned=aligned.replace(b"\n",b"\r\n")
        same=aligned==before
        result={k[8:]:v for k,v in prior.items() if k.startswith("revised_")}
        if not same:
            values=at.evaluate(case,[])
            result={k:values.get(k,"") for k in result}
        records.append(dict(test=name,original_columns_identical=same,
                            previous_sha256=sha256(before).hexdigest(),current_aligned_sha256=sha256(aligned).hexdigest(),
                            **{"stage3b_"+k[8:]:v for k,v in prior.items() if k.startswith("revised_")},
                            **result))
    save("Stage3BCommonCases",records)
    print("Exact common traces",sum(x["original_columns_identical"] for x in records),len(records))
    print("Outcome changes",[(x["test"],x["stage3b_outcome"],x["outcome"]) for x in records if x["outcome"]!=x["stage3b_outcome"]])


def tables():
    def collect(suffix):
        return [x for f in ("Original","Before","Sensitivity","Candidate","Second","Third","Trial","Attenuation","Authority","Run")
                if not (f=="Attenuation" and suffix=="Moments")
                for x in rows(root/(f+suffix+".csv"))]
    records=collect("Summary")
    actual=[x for x in records if x["run"]=="Run"]
    save("Stage3CResults",actual)
    save("GuardTerminations",[r for r in records if r["status"]!="Completed"])
    save("ThrottleAndModeLimits",[r for r in actual if r.get("withdrawal_s") or
        any(float(r.get(k,0))>0 for k in ("high_s","idle_s","limited_s","bounded_s"))])

    save("PitchMomentBreakdown",collect("Moments"))
    events=collect("Events")
    save("AutopilotEligibilityTests",events)
    save("MachBoundaryTests",rows(root/"Run/Boundary.csv"))
    def tab(name,predicate):
        save(name,[x for x in records if predicate(x["test"],x)])
    tab("A320TailwindBeforeAfter",lambda t,x:t=="A320_BASE_C_Normal_Tail")
    tab("LowEnergySensitivityMatrix",lambda t,x:"Tail" in t)
    tab("DynamicPressureMarginTests",lambda t,x:"Tail" in t or "Retract" in t)
    tab("PostAutopilotWithdrawalTests",lambda t,x:x.get("withdrawal_s") or "Drop" in t)
    tab("ManualNormalLawHandoverTests",lambda t,x:any(k in t for k in ["Drop","Disconnect","Take","Loss","Manual"]))
    tab("AlphaProtectionAuthorityTests",lambda t,x:float(x.get("prot_s",0))>0 or "GustLong" in t)
    tab("AutomaticTrimInteractionTests",lambda t,x:"Trim" in t or "Drop" in t or t.endswith("_Tail"))
    tab("A380TailwindComparison",lambda t,x:t.startswith("A380") and "Tail" in t)
    tab("FlapRetractionSpeedMarginTests",lambda t,x:"Retract" in t)
    tab("HeavyA380ThrustLimitedTests",lambda t,x:t.startswith("A380_BASE_B"))
    tab("EnergyLimitRestorationTests",lambda t,x:"Restore" in t or t=="A380_BASE_B_Normal_Turn")
    tab("IdleDescentTests",lambda t,x:"IdleDescent" in t)
    tab("TurbulenceRobustnessTests",lambda t,x:any(k in t for k in ["Seed","Rough","Turbulence","Noise"]))
    tab("ThrottleHuntingMetrics",lambda t,x:x.get("hunting")=="True" or "Seed" in t or "Turbulence" in t)
    tab("ExtendedGustTests",lambda t,x:"GustLong" in t)
    tab("HeavyA320ApproachRegression",lambda t,x:t.startswith("A320_BASE_D"))
    tab("NominalPerformanceRegression",lambda t,x:t.split("_Normal_")[-1] in
        ("Hold","Glide","Transfer","Turn","Climb","Increase","Decrease","MachUp","MachDown","Long","Capture60"))
    tab("TimestepConvergence",lambda t,x:any(k in t for k in
        ["Tail","Hz","Gust","Retract","Turn","Turbulence","MaxClimb","Rough","Capture","Increase","TakePower"]))
    rates=[]
    index={r["test"]:r for r in actual}
    import re
    for name,r in index.items():
        base,short=name.split("_Normal_")
        match=re.fullmatch(r"([a-zA-Z]+?)(Hz)?(30|60|120|240)",short)
        if not match or match[1]=="Seed" or match[3]=="60":
            continue
        tag=match[1]
        key=base+"_Normal_"+("Turbulence" if tag=="Rough" else tag)
        if key not in index:
            key+="60"
        if key not in index or key==name:
            continue
        ref=index[key]
        result=dict(test=name,hz=match[3],matched_60=key,
                    same_outcome=all(r[k]==ref[k] for k in ("status","ap_end","at_end","withdrawal_reason")))
        for field in ("final_cas","min_cas","min_margin","min_q_Pa","alpha_max","pitch_max","prot_s",
                      "final_relief","withdrawal_s","throttle_TV","final_vs","alt_final","effective_rms10"):
            if r[field] and ref[field]:
                result["delta_"+field]=float(r[field])-float(ref[field])
        rates.append(result)
    save("MatchedRates",rates)
    print(len(rates),"rate comparisons",sum(not r["same_outcome"] for r in rates),"different",
          max(abs(r["delta_final_cas"]) for r in rates))
    for group in ("Run","Before","Sensitivity","Original"):
        group_records=[x for x in records if x["run"]==group]
        print(group,len(group_records),Counter(x["status"] for x in group_records))
    print("Missing data",[r["test"] for r in actual if not r.get("min_cas")])
    print("Nonfinite",[r["test"] for r in actual if r.get("finite")=="False"])


def manifest():
    records=[]
    for folder in ("Original","Before","Candidate","Second","Third","Trial","Sensitivity","Attenuation","Run","Authority"):
        for r in rows(root/(folder+"Summary.csv")):
            records.append(dict(suite=folder,case=r["test"],status=r["status"],detail=r["detail"],
                withdrawal=r.get("withdrawal_reason",""),limited_s=r.get("limited_s",""),
                hunting=r.get("hunting",""),at_end=r.get("at_end",""),ap_end=r.get("ap_end","")))
    for r in rows(root/"Phases/PhaseSummary.csv"):
        records.append(dict(suite="Phases",case=r["test"],status=r["status"]))
    for p in sorted(root.rglob("*.exit")):
        status=p.read_text().strip().split()
        records.append(dict(suite="Process",case=p.relative_to(root).as_posix(),
            status="Exit 0" if status[-1]=="0" else "Failed launch" if len(status)==1 else "Failed",
            detail=" ".join(status)))
    for title in ("RuntimeVerification","VideoVerification","ReplayCompatibility"):
        for r in rows(root/(title+".csv")):
            records.append(dict(suite=title,case=r["run"]+" "+r.get("test",r.get("video","native")),
                                status=r.get("result",r.get("decode",r.get("status","")))))
    for line in (root/"CTestFinal.log").read_text().splitlines():
        if "Test" in line and "#" in line and "FlightSimulator." in line:
            records.append(dict(suite="CTest",case=line.split("FlightSimulator.")[1].split(".")[0],
                                status="Passed" if "Passed" in line else "Review",detail=line.strip()))
    for i in range(1,7):
        records.append(dict(suite="Build",case="Build"+str(i)+".log",status="Failed" if i==3 else "Built",
                            detail="LNK1168 while previous suite using EXE" if i==3 else "RelWithDebInfo"))
    records.extend([
        dict(suite="Candidate",case="Trial release unit check",status="Failed",
             detail="Return 22. Test allowed 20 s at up to 4 m/s relief and as little as 0.1 m/s² release. Verified finite release by 40 s, preserving the flight screens."),
        dict(suite="Input",case="Physical joystick",status="Not tested",detail="Scripted pilot inputs only"),
        dict(suite="Input",case="Human piloting",status="Not tested",detail="Scripted runtime")])
    save("TestManifest",records)


def package():
    from report_harrier_stage6 import digest
    full=set()
    for p in root.rglob("*"):
        if not p.is_file() or p.name.endswith("Manifest.json") or p.name=="Verification.json":
            continue
        part=p.relative_to(root).parts[0]
        if part in ("After","Stage1","Stage2","Disabled","DisabledB","Exact","ExactB") or part.endswith("Repeat"):
            if p.suffix not in (".log",".err",".exit"): continue
        if part in ("Before","Original") and p.parent.name=="Telemetry" and not any(
            k in p.name for k in ("Tail","GustLong","Seed","Turbulence","MaxClimb","IdleDescent",
                                  "REF_CONF2_Normal_Retract","BASE_B_Normal_Turn")): continue
        full.add(p)
    aliases=[]
    canonical={}
    for p in sorted(full,key=lambda x:(x.relative_to(root).parts[0]!="Run",x)):
        if p.parent.name!="Telemetry" or p.suffix!=".csv": continue
        h=digest(p)
        if h in canonical:
            aliases.append(dict(duplicate=p.relative_to(root).as_posix(),canonical=canonical[h],sha256=h))
            full.remove(p)
        else:
            canonical[h]=p.relative_to(root).as_posix()
    if aliases:
        save("TraceAliases",aliases)
        full.add(root/"TraceAliases.csv")
    review=set()
    for p in full:
        part=p.relative_to(root).parts[0]
        if p.parent==root and p.suffix in (".md",".csv",".txt",".log"):
            review.add(p)
        if part in ("Before","Original") and p.name=="A320_BASE_C_Normal_Tail.csv":
            review.add(p)
        if part=="Run" and p.stem in ("A380_BASE_A_Normal_Seed441","A320_BASE_B_Normal_MaxClimb",
                                      "A320_BASE_B_Normal_Turn","A380_BASE_A_Normal_MaxClimb"):
            continue
        if part=="Run" and p.suffix==".csv" and (
            p.parent.name==part or p.stem.endswith(("BASE_C_Normal_Tail","BASE_C_Normal_TailAir",
                "BASE_C_Normal_TailLate","BASE_A_Normal_Seed441","BASE_B_Normal_Turn",
                "BASE_A_Normal_MaxClimb","BASE_B_Normal_MaxClimb","BASE_C_Normal_GustLong",
                "REF_CONF2_Normal_Retract","BASE_C_Normal_TailDrop","BASE_C_Normal_TailWind7"))):
            review.add(p)
        if part.endswith("LXGBFinal") and (p.suffix.lower()==".bin" or p.name.endswith(("_Heading.png","_Enlarged.png","_Cockpit.mp4.png","_Exterior.mp4.png","F11.png"))):
            review.add(p)
        if part.endswith(("IdleRecorded","MaxRetryRecorded")) and p.suffix.lower()==".bin": review.add(p)
        if part.endswith(("IdleRecorded","MaxRetryRecorded")) and p.name.endswith(("_Energy.png","_Stop.png","_Release.png","_Bound.png","_Independent.png")):
            review.add(p)
    checks=[]
    for suffix,selected,manifest in [("_Review",review,"ReviewManifest.json"),("",full,"ArchiveManifest.json")]:
        destination=root.parent/(root.name+suffix+".zip")
        temporary=destination.with_suffix(".zip.partial")
        if destination.exists() or temporary.exists():
            raise FileExistsError(destination)
        info=archive(root,temporary,selected,full,manifest)
        temporary.rename(destination)
        assert destination.stat().st_size==info["bytes"]
        info["path"]=str(destination)
        checks.append(info)
        print(info,flush=True)
    (root/"Verification.json").write_text(json.dumps(checks,indent=2))


def runtime():
    at.runtime()
    at.performance()
    # The two measurement sources share variant names. Keep their units
    # and populations separate even when a variant label is identical.
    from collections import defaultdict
    from report_airbus_autopilot import percentiles
    samples=defaultdict(list)
    for r in rows(root/"Perf/StepPerformance.csv"):
        if float(r["t_s"])>=4:
            samples[r["test"][:4],"physics",r["test"].split("_Normal_")[1].split("_")[0]].append(float(r["physics_us"]))
    for r in rows(root/"Perf/Kernel.csv"):
        samples[r["aircraft"],"kernel",r["operation"]].append(float(r["us"]))
    save("PerformanceComparison",[dict(aircraft=a,source=s,operation=o,unit="us",**percentiles(v))
                                  for (a,s,o),v in samples.items()])
    checks=rows(root/"RuntimeVerification.csv")
    save("EnergyAnnunciationVerification",[x for x in checks if "Max" in x["run"] or "Idle" in x["run"]])


if __name__=="__main__":
    for task in sys.argv[2:]:
        if task in ("runtime","regression","tables","package","nominal","manifest"):
            globals()[task]()
        else:
            analyse(task)
