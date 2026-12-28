"""Summarize and package the A380 six-surface calibration."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import statistics
from zipfile import ZipFile, ZIP_DEFLATED


def read(path):
    with path.open(encoding="utf-8-sig",newline="") as stream:
        return list(csv.DictReader(stream))


def write(path, header, rows):
    with path.open("w",encoding="utf-8",newline="") as stream:
        out=csv.writer(stream)
        out.writerow(header)
        out.writerows(rows)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream,"sha256").hexdigest()


def compare(root,name,before,revised,selector=lambda p:True):
    originals={p.relative_to(before) for p in before.rglob("*.csv") if selector(p.relative_to(before))}
    results={p.relative_to(revised) for p in revised.rglob("*.csv") if selector(p.relative_to(revised))}
    rows=[]
    for name_relative in sorted(originals|results):
        if name_relative not in originals or name_relative not in results:
            state="Missing"
        elif digest(before/name_relative)==digest(revised/name_relative):
            state="Byte-identical"
        else:
            state="Different"
        rows.append((name_relative.as_posix(),state))
    write(root/(name+".csv"),("file","status"),rows)
    return dict(Counter(r[1] for r in rows))


def comparison_tables(root):
    before=root/"Before"
    revised=root/"Final"
    archived=root.parent
    regressions={
        "DeterminismComparison":(revised,root/"Repeat",lambda p:True),
        "Stage1ReferenceCheck":(archived/"A380IndependentAileronScheduling_20261228_203254_111"/"FinalResults",before,lambda p:True),
        "CleanPolarRegression":(root/"BeforePolars",root/"RevisedPolars",lambda p:p.name=="HighLiftPolarAfter_Cruise.csv"),
        "HighLiftPolarRegression":(root/"BeforePolars",root/"RevisedPolars",lambda p:p.name in {"HighLiftPolarAfter.csv","SectionHighLiftCoefficients.csv"}),
        "FlareModeRegression":(archived/"A380FlareResponseRefinement_20261228_210713_242"/"Final",root/"FlareRegression",lambda p:True),
        "A320FlareRegression":(archived/"AirbusFlareValidation_20261228_195749_287"/"Final",root/"BothAirbusFlare",lambda p:p.name.startswith("A320_")),
        "GroundPhaseRegression":(archived/"A380IndependentAileronScheduling_20261228_203254_111"/"Regression"/"GroundRun",root/"GroundRegression",lambda p:"Timing" not in p.name),
        "CrossAircraftRegression":(archived/"A380IndependentAileronScheduling_20261228_203254_111"/"Regression"/"GroundRun",root/"GroundRegression",lambda p:p.name.startswith(("A320_","SR22_"))),
        "AutomaticTrimRegression":(archived/"AirbusTrimPhaseValidation_20261228_193214_819"/"Final",root/"TrimRegression",lambda p:p.name.startswith("A320_")),
        "AlphaProtectionRegression":(archived/"AirbusRuntimeAlphaProtectionFix_20261228_163823_659"/"Revised",root/"FBWRegression",lambda p:p.name.startswith("A320_") and ("Alpha" in p.name or "Load" in p.name)),
        "A320RollRegression":(archived/"AirbusRuntimeAlphaProtectionFix_20261228_163823_659"/"Revised",root/"FBWRegression",lambda p:p.name.startswith("A320_") and ("Roll" in p.name or "Bank" in p.name)),
        "SpoilerRegression":(archived/"A380IndependentAileronScheduling_20261228_203254_111"/"Before"/"spoilers",root/"SpoilerRegression",lambda p:True),
    }
    compared={name:compare(root,name,*spec) for name,spec in regressions.items()}
    old_summary={r["test"]:r for r in read(before/"TestManifest.csv")}
    new_summary={r["test"]:r for r in read(revised/"TestManifest.csv")}
    fields=["peak_roll_rate_degps","peak_yaw_rate_degps","peak_abs_beta_deg","peak_bank_deg","peak_nz_g","peak_pitch_rate_degps"]
    rolls=[]
    for name,new in new_summary.items():
        old=old_summary[name]
        rolls.append([name,old["status"],new["status"],old==new,*[value for k in fields for value in (old.get(k),new.get(k))]])
    table=["test","stage1_status","stage2_status","summary_exact",*[f"{k}_{suffix}" for k in fields for suffix in ("before","after")]]
    write(root/"TwoVsSixSurfaceComparison.csv",table,rolls)
    write(root/"YawAndSideslipComparison.csv",table,rolls)
    write(root/"TimestepComparison.csv",table,[r for r in rolls if "_Timestep_" in r[0]])
    write(root/"DirectModeRegression.csv",table,[r for r in rolls if "_Direct_Direct_" in r[0]])
    write(root/"DisabledSchedulingRegression.csv",table,[r for r in rolls if "_Normal_Linked_" in r[0] or r[0].endswith("_Linked")])
    spoiler=[]
    dynamics=[]
    for name,r in new_summary.items():
        paired=name.replace("_Scheduled_","_ScheduledSpoilers_")
        if paired!=name and paired in new_summary:
            wing=new_summary[paired]
            spoiler.append((name,r["peak_roll_rate_degps"],wing["peak_roll_rate_degps"],
                            r["peak_yaw_rate_degps"],wing["peak_yaw_rate_degps"]))
        telemetry=revised/"Telemetry"/f"{name}.csv"
        if not telemetry.exists():
            continue
        samples=read(telemetry)
        active=[row for row in samples if abs(float(row["processed_roll"]))>1.e-4]
        if not active:
            continue
        first=active[0]
        sign=1 if float(first["processed_roll"])>0 else -1
        beginning=float(first["seconds"])
        first_leg=[row for row in active if float(row["processed_roll"])*sign>0]
        peak=max(float(row["p_degps"])*sign for row in first_leg)
        rise=next((float(row["seconds"])-beginning for row in first_leg if float(row["p_degps"])*sign>=.9*peak),"")
        reverse=next((float(row["seconds"]) for row in active if float(row["processed_roll"])*sign<0),None)
        reversal=next((float(row["seconds"])-reverse for row in samples
                       if reverse is not None and float(row["seconds"])>=reverse and float(row["p_degps"])*sign<=0),"")
        late=first_leg[3*len(first_leg)//4:]
        tracking=statistics.mean(abs(float(x["roll_demand_degps"])-float(x["p_degps"])) for x in late)
        overshoot=max(0.,max((float(x["p_degps"])-float(x["roll_demand_degps"]))*sign for x in late))
        final_bank=samples[-1]["bank_deg"]
        maximum_rate=max(abs(float(row[f"{surface}_rate_degps"])) for row in samples for surface in ("li","lm","lo","ri","rm","ro"))
        dynamics.append((name,peak,rise,reversal,tracking,overshoot,final_bank,maximum_rate))
    write(root/"SpoilerInteractionTests.csv",("test","aileron_only_degps","with_spoilers_degps","yaw_aileron_degps","yaw_combined_degps"),spoiler)
    write(root/"RollResponseComparison.csv",("test","peak_first_leg_degps","rise_to_90pct_measured_peak_s","reversal_s",
        "late_tracking_error_degps","late_overshoot_degps","final_bank_deg","maximum_surface_rate_degps"),dynamics)
    geometry0={(r["surface"].split()[0],r["panel"]):r for r in read(before/"AileronGeometryAudit.csv")}
    geometry1={(r["surface"].split()[0],r["panel"]):r for r in read(revised/"AileronGeometryAudit.csv")}
    if set(geometry0)!=set(geometry1):
        raise RuntimeError("The A380 panel identifiers changed")
    geometry=[]
    keys=("area_m2","chord_m","position_x_m","position_y_m","position_z_m","neutral_nx","neutral_ny","neutral_nz")
    for key,old in geometry0.items():
        new=geometry1[key]
        delta=[float(new[n])-float(old[n]) for n in keys]
        geometry.append((*key,new["surface"],*delta))
    write(root/"GeometryConservation.csv",("wing","solver_panel_id","new_surface",*["delta_"+k for k in keys]),geometry)
    state={(r["reference"],float(r["virtual_deg"])):r for r in read(before/"SurfaceAllocationSweep.csv") if r["profile"]=="Scheduled"}
    alpha=[]
    for row in read(revised/"SixSurfaceAllocationSweep.csv"):
        if row["mode"]=="Independent":
            matched=state[(row["reference"],float(row["virtual_command_deg"]))]
            alpha.append((row["reference"],row["virtual_command_deg"],matched["delta_roll_Nm"],row["roll_Nm"],
                          matched["delta_yaw_Nm"],row["yaw_Nm"],matched["delta_pitch_Nm"],row["pitch_Nm"]))
    write(root/"CombinedControlAuthority.csv",("reference","virtual_deg","legacy_roll_Nm","six_roll_Nm","legacy_yaw_Nm",
          "six_yaw_Nm","legacy_pitch_Nm","six_pitch_Nm"),alpha)
    write(root/"ReplayCompatibility.csv",("fixture","readback"),[(r["test"],r["native_fixture"])
        for r in new_summary.values() if r["native_fixture"]])
    render=[]
    for version in ("Before","Revised"):
        folder="RevisedQuiet" if version=="Revised" and (root/"Rendering/RevisedQuiet/FramePerformance.csv").exists() else version
        path=root/"Rendering"/folder/"FramePerformance.csv"
        if not path.exists(): continue
        data=[row for row in read(path) if row["row"]=="frame"]
        def avg(header):
            selected=[float(row[header]) for row in data if row.get(header) and row[header]!="N/A"]
            return statistics.mean(selected) if selected else ""
        interval=avg("interval_ms")
        render.append((version,len(data),interval,1000/interval if interval else "",avg("frame_wall_ms"),
                       avg("tracked_draw_calls"),avg("submitted_triangles")))
    write(root/"RenderingPerformance.csv",("version","rows","mean_interval_ms","fps","mean_frame_cpu_ms","mean_draws","mean_triangles"),render)
    stats={"regressions":compared,"airborne":dict(Counter(r["status"] for r in new_summary.values())),
           "flight_phases":dict(Counter(r["status"] for r in read(revised/"FlightPhases/PhaseSummary.csv"))),
           "geometry_maximum_delta":max(abs(value) for row in geometry for value in row[3:])}
    (root/"NumericalSummary.json").write_text(json.dumps(stats,indent=2),encoding="utf-8")
    return stats


def package(root):
    denied={"FullArchiveManifest.json","ReviewArchiveManifest.json","ArchiveVerification.json"}
    files={p.relative_to(root) for child in root.iterdir() if child.name!="RenderBaselineAssets"
           for p in ([child] if child.is_file() else child.rglob("*"))
           if p.is_file() and p.name not in denied and p.suffix not in {".obj",".exe",".pdb",".rsp"} and "settings" not in p.parts}
    failed={r["test"] for r in read(root/"Final/TestManifest.csv") if r["status"]!="Completed"}
    selectors=("A380_BASE_A_Normal_Scheduled_Right","A380_BASE_B_Normal_Scheduled_Right",
               "A380_BASE_C_Normal_Linked_Right","A380_BASE_C_Normal_Scheduled_Right",
               "A380_BASE_C_Normal_ScheduledSpoilers_Right","A380_ROLL_LOW_Normal_Scheduled_Right",
               "A380_500000_Departure_Scheduled","A380_350000_Landing_Scheduled","A380_350000_Bounce_Scheduled")
    def review(p):
        if p.parts[0]=="Visual":
            return p.suffix.lower()!=".mp4"
        if p.parts[0] in {"Before","Repeat","FBWRegression","TrimRegression","GroundRegression","FlareRegression",
                           "BeforePolars","RevisedPolars","BothAirbusFlare","SpoilerRegression"}:
            return len(p.parts)==2 and not ".bin" in p.name
        if p.parts[0]=="Final" and ("Telemetry" in p.parts or ".bin" in p.name):
            return p.stem in failed or p.stem.removesuffix(".bin") in selectors
        return True
    result=[]
    for suffix,paths in (("_Review",{p for p in files if review(p)}),("",files)):
        archive=root.with_name(root.name+suffix+".zip")
        stage=archive.with_suffix(".zip.partial")
        index="ReviewArchiveManifest.json" if suffix else "FullArchiveManifest.json"
        entries={p.as_posix():{"sha256":digest(root/p),"size":(root/p).stat().st_size} for p in sorted(paths)}
        inventory={"entries":entries,"entries_including_manifest":len(entries)+1,"omitted":[p.as_posix() for p in sorted(files-paths)]}
        content=json.dumps(inventory,indent=2)
        (root/index).write_text(content,encoding="utf-8")
        with ZipFile(stage,"w",ZIP_DEFLATED,compresslevel=2) as z:
            for p in sorted(paths):
                z.write(root/p,p.as_posix())
            z.writestr(index,content)
        with ZipFile(stage) as z:
            if z.testzip() or z.read(index).decode()!=content or len(z.namelist())!=inventory["entries_including_manifest"]:
                raise RuntimeError("Archive CRC, manifest or count mismatch")
            if set(z.namelist())!=set(entries)|{index}:
                raise RuntimeError("Archive contains unexpected entries")
            for filename,expected in entries.items():
                with z.open(filename) as file:
                    if z.getinfo(filename).file_size!=expected["size"] or hashlib.file_digest(file,"sha256").hexdigest()!=expected["sha256"]:
                        raise RuntimeError("Archive content mismatch: "+filename)
        stage.replace(archive)
        result.append({"path":str(archive),"bytes":archive.stat().st_size,"entries":len(entries)+1,"CRC_SHA256":"verified"})
        print(json.dumps(result[-1]),flush=True)
    (root/"ArchiveVerification.json").write_text(json.dumps(result,indent=2),encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    parser.add_argument("--package",action="store_true")
    args=parser.parse_args()
    if args.package:
        package(args.root.resolve())
    else:
        print(json.dumps(comparison_tables(args.root.resolve()),indent=2))

if __name__=="__main__":
    main()
