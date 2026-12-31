"""Stage 4 evidence processing. Run with results directory, Stage 3C directory and action."""
import csv, json, hashlib, statistics, sys, subprocess, shutil
from pathlib import Path
from collections import Counter
from report_harrier_stage6 import digest, rows, write_rows, comparison, archive
root, old = map(Path, sys.argv[1:3])

def save(name, data):
    write_rows(root/(name+".csv"),list(data))

def numerical(stage4_only=False):
    checks=comparison(root/"Final", root/"FinalRepeat")
    save("DeterminismComparison",checks)
    print("repeat",Counter(r["status"] for r in checks))
    pairs=[]
    for a in sorted((root/"Final/Telemetry").glob("*_Base.csv")):
        b=a.with_name(a.name.replace("_Base.csv","_FCU.csv"))
        first,second=digest(a),digest(b)
        pairs.append(dict(case=a.stem[:-5],baseline=first,FCU=second,status="Identical" if first==second else "Different"))
    save("CockpitCommandEquivalence",pairs)
    save("FlightDirectorIsolationTests",[r for r in pairs if "Manual" in r["case"]])
    print("pairs",Counter(r["status"] for r in pairs))
    events=rows(root/"Final/Modes.csv")
    save("ModeTransitionTests",[r for n,r in enumerate(events) if not n or any(r[k]!=events[n-1][k] for k in
        ("case_id","ap","fd","at","vertical","lateral","armed","vertical_limit","thrust_limit"))])
    save("FlightDirectorGuidanceTests",[r for r in events if r["fd"]=="FD" and float(r["time"]) in (4,8,12,30,60)])
    tests=rows(root/"Final/FCUControlTests.csv")
    save("FCUControlTests",tests)
    for name,ids in [("HeadingTrackControlTests","23"),("SpeedMachControlTests","01"),("AltitudeVerticalSpeedTests","45")]:
        save(name,[r for r in tests if r["test"][-1] in ids or (ids=="23" and r["test"].endswith(("Wrap","North")))])
    save("FMAStateTests",[r for r in tests if not r["test"][-1].isdigit()])
    save("EnergyAnnunciationTests",[r for r in events if r["thrust_limit"] or r["vertical_limit"]=="V/S LIM"])
    if stage4_only: return
    for title,groups in [("Stage3CRegression",dict(Run="Run",Authority="Authority",Phases="Phases",Original="Original")),
                         ("CrossAircraftRegression",dict(After="After",Stage1="Stage1",Stage2="Stage2",Disabled="Exact",Before3B="ExactB"))]:
        results=[]
        for tag,base in groups.items():
            data=comparison(old/base,root/tag)
            for r in data:
                path=r["file"]
                if r["status"]=="Different" and path.endswith(("SolverCost.csv","SpoilerEvaluationCost.csv")):
                    def physical(p):
                        return [{k:v for k,v in row.items() if not k.endswith("_us")} for row in rows(p/path)]
                    if physical(root/tag)==physical(old/base): r["status"]="Timing fields only"
                if r["status"]=="Different" and tag=="Original":
                    a,b=rows(old/base/path),rows(root/tag/path)
                    keys={k for x,y in zip(a,b) for k in x if x[k]!=y[k]}
                    if len(a)==len(b) and keys and keys<={"ap_reason","at_reason"}:
                        r["status"]="Diagnostic text only"
                        r["columns"]=" ".join(sorted(keys))
                results.append(dict(group=tag,**r))
            print(tag,Counter(r["status"] for r in data),flush=True)
        save(title,results)
    save("Stage3COutcomes",rows(root/"Run/Cases.csv"))

def perf():
    data=[]
    def add(folder,case,key,values):
        x=sorted(values)
        if x:
            data.append(dict(run=folder.name,case=case,metric=key,n=len(x),mean=statistics.mean(x),median=statistics.median(x),
                p95=x[int(.95*(len(x)-1))],p99=x[int(.99*(len(x)-1))],fps=1000/statistics.mean(x) if key=="interval_ms" and sum(x)>0 else ""))
    for folder in [*root.iterdir(),old/"A320LXGBFinal",old/"A380LXGBFinal"]:
        if not folder.is_dir():continue
        for f in folder.glob("Strip_*.csv"):
            samples=rows(f)
            for k in ("snapshot_ns","fcu_ns","paint_ns","allocation"):
                add(folder,f.stem,k,[float(r[k]) for r in samples if k!="paint_ns" or float(r[k])>0])
            add(folder,f.stem,"uploads",[int(float(r["paint_ns"])>0) for r in samples])
        for f in list(folder.glob("Frames*.csv"))+list(folder.glob("Matched*.csv")):
            samples=[r for r in rows(f) if r["row"]=="frame"]
            for k in ("interval_ms","frame_wall_ms","frame_thread_ms","physics_wall_ms","pfd_paint_ms","pfd_cache_hits","pfd_cache_misses","ewd_paint_ms","instrument_updates_wall_ms"):
                add(folder,f.stem,k,[float(r[k]) for r in samples if r.get(k) and (not k.endswith("paint_ms") or float(r[k])>0)])
    if (root/"FDbench/PfdRaster.csv").exists():
        raster=rows(root/"FDbench/PfdRaster.csv")
        for k in range(3):
            add(root/"FDbench","PFD "+str(k),"raster_ns",[float(r["ns"]) for r in raster if int(r["mode"])==k])
    for tag in ("Before","Bench","FDbench"):
        for mode in ("Manual","Stage1","Stage2","Alone","Combined"):
            x=[r for path in (root/tag).glob("Matched_"+mode+"_*.csv") for r in rows(path) if r["row"]=="frame"]
            for key in ("interval_ms","frame_wall_ms","pfd_paint_ms","physics_wall_ms","ewd_paint_ms"):
                add(root/tag,mode,key,[float(r[key]) for r in x if r.get(key) and float(r[key])>0])
        samples=[r for path in (root/tag).glob("Strip_*.csv") for r in rows(path)]
        for key in ("snapshot_ns","fcu_ns","paint_ns"):
            add(root/tag,"All",key,[int(r[key]) for r in samples if int(r[key])])
    save("PerformanceComparison",data)

def runtime():
    tests=[]; replay=[]; video=[]
    for f in sorted(root.glob("*/VisualVerification.csv")):
        tests.extend(dict(run=f.parent.name,test=r["test"],status=r["result"]) for r in rows(f))
        replay.extend(dict(run=f.parent.name,**r) for r in rows(f.with_name("ReplayCompatibility.csv")))
        for mp in f.parent.glob("*.mp4"):
            frame=mp.with_suffix(".png")
            if not frame.exists():
                subprocess.run(["ffmpeg","-loglevel","error","-ss","0.5","-i",str(mp),"-frames:v","1",str(frame)],check=True)
            result=subprocess.run(["ffmpeg","-xerror","-loglevel","error","-i",str(mp),"-f","null","-"],capture_output=True)
            video.append(dict(run=f.parent.name,file=mp.name,size=mp.stat().st_size,status="PASS" if not result.returncode else "FAIL",frame=frame.name))
    save("RuntimeVerification",tests)
    save("ReplayCompatibility",replay)
    visual=[]
    for p in sorted(root.glob("*/*.png")):
        dims=p.read_bytes()[16:24]
        visual.append(dict(image=p.relative_to(root).as_posix(),width=int.from_bytes(dims[:4],"big"),height=int.from_bytes(dims[4:],"big"),
            review="pre-change frame, use Resize disconnect" if "Withdrawal" in p.name else
            "capture-to-hold boundary, see a380Held" if p.name=="A380_Hold.png" and p.parent.name in ("a380EGLL","a380LXGB") else
            "inspected at native scale, instrument area" if (p.parent.name.endswith("LXGB") and p.stem.split("_")[-1] in ("FD","Armed","Heading","Capture","Mach","Replay","Hold")) or
            (p.parent.name.endswith("Limit") and "Energy" in p.name) or
            (p.parent.name,p.name) in {("a380Held","A380_Hold.png"),("a320LXGB","A320_Small.png"),("a320Resize","A320_Disconnect.png"),("a380Resize","A380_LargeFD.png"),("a320LXGB","A320_Cockpit.png"),("a380EGLL","A380_Cockpit.png"),("a320EGLL","A320_Exterior.png"),("a380LXGB","A380_Exterior.png")} else
            "capture inventory, see engineering report for inspected subset"))
    save("VisualVerification",visual)
    save("VideoVerification",video)
    for name,keys in [("FCUSynchronisationTests",["F11"]),("ManualTakeoverTests",["takeover","independent","disconnect","keyboard"]),("MouseInputIsolationTests",["mouse","isolation"])]:
        save(name,[r for r in tests if any(k in r["test"] for k in keys)])
    perf()

def package():
    full={p for p in root.iterdir() if p.suffix in (".csv",".md",".log",".err") and p.is_file()}
    full.update((root/"Source").glob("*"))
    full.add(root/"Pairs/Modes.csv")
    full.update(root.glob("After/*.err"))
    full.update(root.glob("After/*.log"))
    for folder in root.iterdir():
        if not folder.is_dir(): continue
        if (folder/"VisualVerification.csv").exists() or folder.name=="Final":
            full.update(p for p in folder.rglob("*") if p.is_file())
    for name in ("A320_BASE_C_Normal_Tail","A320_BASE_C_Normal_TailDrop","A380_BASE_B_Normal_MaxClimb"):
        full.update((root/"Run/Telemetry").glob(name+"*.csv") if name.endswith("Drop") else (root/"Run/Telemetry").glob(name+".csv"))
    review={p for p in full if p.parent==root or p.parent.name=="Source" or (p.suffix==".csv" and p.parent.name!="Telemetry")
            or (p.parent.name=="Telemetry" and p.name.endswith(("_Manual_FCU.csv","_Climb_FCU.csv","_Track_FCU.csv","_Limit_FCU.csv","_Tail.csv")))
            or (p.parent.name.startswith("a") and p.parent.name.endswith(("LXGB","Limit","Resize","Held")) and p.suffix in (".png",".bin",".json"))}
    checks=[]
    for group,suffix,key in [(review,"_Review","ReviewManifest.json"),(full,"","ArchiveManifest.json")]:
        path=root.with_name(root.name+suffix+".zip")
        partial=path.with_suffix(".zip.partial")
        check=archive(root,partial,group,full,key)
        partial.replace(path)
        assert path.stat().st_size==check["bytes"]
        checks.append(dict(check,path=str(path),digest=digest(path)))
        print(checks[-1],flush=True)
    (root/"Verification.json").write_text(json.dumps(checks,indent=2))

if __name__=="__main__":
    {"numerical":numerical,"runtime":runtime,"package":package}[sys.argv[3]]()
