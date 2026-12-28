"""Summarize and archive deterministic A380 flare-response evidence."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

from report_airbus_flare import compare, digest, read

def write(path, fields, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        table = csv.DictWriter(stream, fields)
        table.writeheader()
        table.writerows(rows)

def numeric(row, name):
    return float(row[name])

def at(rows, seconds):
    return min(rows, key=lambda row: abs(numeric(row, "seconds") - seconds)) if seconds >= 0 else {}

def field(row, key, sign=1):
    return sign*numeric(row, key) if row else ""

def summarize(root):
    final = root/"Final"
    manifest = read(final/"PhaseSummary.csv")
    summary = []
    moments = []
    contacts = []
    sequences = {}
    for entry in manifest:
        name = entry["test"]
        source = final/"Telemetry"/f"{name}.csv"
        if not source.is_file():
            summary.append({"test": name, "status": entry["status"], "duration": entry["seconds"]})
            continue
        rows = read(source)
        sequences[name] = rows
        first_main = numeric(entry, "first_main_s")
        first_nose = numeric(entry, "first_nose_s")
        main = at(rows, first_main)
        nose = at(rows, first_nose)
        after = at(rows, first_main+.2) if main else {}
        active = [r for r in rows if r["flare_mode"] == "Flare"]
        capture = active[0] if active else {}
        release = next((r for r in rows if r["flare_mode"] == "Go-around"), {})
        wheels = [k.removesuffix("_normal_N") for k in rows[0] if k.startswith("wheel_") and k.endswith("_normal_N")]
        nose_wheel = next((w for w in wheels if "frontwheel" in w.lower() or "nose" in w.lower()),
                          min(wheels, key=lambda w: numeric(rows[0], w+"_unloaded_z_m")))
        first_loaded = {}
        for w in wheels:
            loaded = next((r for r in rows if numeric(r,w+"_loaded") > 0), {})
            first_loaded[w] = field(loaded,"seconds")
            contacts.append({
                "test": name, "leg": w, "first_contact_s": field(loaded,"seconds"),
                "airframe_pitch_deg": field(loaded,"pitch_deg"),
                "unloaded_point_vertical_mps": field(loaded,w+"_unloaded_vertical_mps"),
                "peak_normal_N": max(numeric(r,w+"_normal_N") for r in rows),
                "peak_compression_m": max(numeric(r,w+"_compression_m") for r in rows),
            })
        first_leg = min((w for w in wheels if first_loaded[w] != ""), key=first_loaded.get, default="")
        for scope, sample in (("capture",capture),("1s before main",at(rows,first_main-1) if main else {}),
                              ("precontact step",at(rows,first_main-1/60) if main else {}),
                              ("main contact",main),("nose contact",nose),("main +0.2 s",after)):
            if sample:
                moments.append({"test": name, "event": scope, **{k:sample[k] for k in (
                    "seconds","pitch_deg","pitch_rate_degps","pitch_accel_degps2","pilot_pitch","flare_seed_deg",
                    "flare_pilot_term_deg","flare_rate_term_deg","flare_total_cue_deg","flare_speed_cue_deg",
                    "flare_target_deg","normal_pitch_demand_deg","elevator_target_deg","elevator_actual_deg",
                    "ths_actual_L_deg","wing_lift_N","tail_lift_N","tail_wake_y_weighted_mps","wing_L_pitch_Nm",
                    "wing_R_pitch_Nm","tail_L_pitch_Nm","tail_R_pitch_Nm","aero_pitch_Nm","thrust_pitch_Nm",
                    "ground_pitch_Nm","rigid_body_pitch_Nm")}})
        blend_end = [r for r in rows if numeric(r,"flare_trim_hold")>0]
        hold = [numeric(r,"ths_actual_L_deg") for r in blend_end]
        agl = [numeric(r,"lowest_main_extra_clearance_m") for r in rows]
        bounce, recontact = numeric(entry,"contact_loss_s"), numeric(entry,"recontact_s")
        go_time = numeric(entry,"go_around_command_s")
        post_go = [r for r in rows if go_time>=0 and numeric(r,"seconds")>=go_time]
        samples_after_release = [r for r in post_go if numeric(r,"flare_blend")==0] if release else []
        trim_restart = next((r for r in post_go if abs(numeric(r,"auto_rate_degps"))>1.e-6),{})
        summary.append({
            "test": name,"status": entry["status"],"duration": entry["seconds"],"native_replay": entry["native_replay"],
            "first_main_s": first_main,"first_nose_s": first_nose,"first_gear": first_leg,
            "main_to_nose_s": first_nose-first_main if main and nose else "",
            "pitch_at_capture_deg": field(capture,"pitch_deg"), "pitch_rate_at_capture_degps": field(capture,"pitch_rate_degps"),
            "capture_time_s": field(capture,"seconds"), "peak_flare_pitch_deg": max((numeric(r,"pitch_deg") for r in active),default=""),
            "peak_flare_pitch_rate_degps": max((abs(numeric(r,"pitch_rate_degps")) for r in active),default=""),
            "pitch_at_main_deg": field(main,"pitch_deg"),"sink_at_main_mps": field(main,"vertical_speed_mps",-1),
            "true_air_path_sink_at_main_mps": -numeric(main,"TAS_kt")*.514444*math.sin(math.radians(numeric(main,"gamma_deg"))) if main else "",
            "pitch_rate_after_main_degps": field(after,"pitch_rate_degps"),
            "nose_point_sink_at_contact_mps": field(nose,nose_wheel+"_unloaded_vertical_mps",-1),
            "peak_wheel_N": max(numeric(r,w+"_normal_N") for r in rows for w in wheels),
            "peak_total_wheel_N": max(sum(numeric(r,w+"_normal_N") for w in wheels) for r in rows),
            "max_compression_m": max(numeric(r,w+"_compression_m") for r in rows for w in wheels),
            "peak_abs_elevator_deg": max(abs(numeric(r,"elevator_actual_deg")) for r in rows),
            "flare_hold_ths_range_deg": max(hold)-min(hold) if hold else 0.,
            "flare_hold_peak_auto_degps": max((abs(numeric(r,"auto_rate_degps")) for r in blend_end),default=0.),
            "peak_nz": entry["peak_nz"], "min_main_clearance_m": min(agl),
            "peak_abs_roll_rate_degps": max(abs(numeric(r,"roll_rate_degps")) for r in rows),
            "peak_abs_sideslip_deg": max(abs(numeric(r,"sideslip_deg")) for r in rows),
            "peak_alpha_weight": max(numeric(r,"alpha_weight") for r in rows),
            "flare_protection_priority_frames": sum(numeric(r,"flare_priority")>0 for r in rows),
            "bounce_s": bounce, "recontact_s": recontact, "bounce_duration_s": recontact-bounce if bounce>=0 and recontact>=0 else "",
            "clearance_peak_during_bounce_m": max((numeric(r,"lowest_main_extra_clearance_m") for r in rows
                if bounce>=0 and bounce<=numeric(r,"seconds")<=recontact),default=""),
            "max_elevator_target_step_deg": max((abs(numeric(l,"elevator_target_deg")-numeric(r,"elevator_target_deg")) for l,r in zip(rows,rows[1:])),default=0.),
            "go_around_thrust_s": go_time, "go_around_flare_release_s": field(release,"seconds"),
            "go_around_blend_resolved_s": field(samples_after_release[0],"seconds") if samples_after_release else "",
            "go_around_max_pitch_deg": max((numeric(r,"pitch_deg") for r in post_go),default=""),
            "go_around_trim_restarts_s": field(trim_restart,"seconds"),
            "go_around_final_clearance_m": field(rows[-1],"lowest_main_extra_clearance_m") if post_go else "",
            "go_around_final_fpa_deg": field(rows[-1],"gamma_deg") if post_go else "",
        })
    columns = list(dict.fromkeys(k for row in summary for k in row))
    write(root/"TestManifest.csv", columns, summary)
    summaries = {
        "HistoricalFlareReproduction": ("_Historical_",),"OpenLoopPilotComparison":("_OpenLoop_",),
        "ClosedLoopPilotComparison":("_Common_",),"FlareCandidateComparison":("_HalfCue_","_ReducedDamping_","_Stick29_"),
        "PilotInputSensitivity":("_Earlier_","_Later_","_LowAft_","_HeldAft_","_HigherSink_"),
        "BounceComparison":("_Bounce_",),"GoAroundComparison":("_Go",),"AileronPhaseComparison":("_ApproachRoll_",),
        "FinalLandingComparison":("_Historical_","_Common_"),"AlphaProtectionCases":("_AlphaRecovery_",),
        "DirectModeCases":("_Direct_",),
    }
    for table, filters in summaries.items():
        write(root/(table+".csv"),columns,[r for r in summary if any(f in r["test"] for f in filters)])
    write(root/"TouchdownContactTiming.csv",list(contacts[0]),contacts)
    write(root/"LandingWheelLoadComparison.csv",list(contacts[0]),contacts)
    write(root/"PitchMomentBreakdown.csv",list(moments[0]),moments)
    diverge=[]
    for name, first in sequences.items():
        if not name.endswith("_Off") or "_OpenLoop_" not in name:
            continue
        second=sequences.get(name.removesuffix("_Off")+"_On",[])
        for threshold in (.05,.2,.5,1.):
            event=next(((a,b) for a,b in zip(first,second)
                        if abs(numeric(a,"pitch_deg")-numeric(b,"pitch_deg"))>=threshold),None)
            if event:
                a,b=event
                diverge.append({"test":name,"threshold_deg":threshold,"seconds":b["seconds"],
                    "flare_clearance_m":b["flare_agl_m"],"flare_blend":b["flare_blend"],"pilot_pitch_off":a["pilot_pitch"],
                    "pilot_pitch_on":b["pilot_pitch"],"flare_cue_deg":b["flare_total_cue_deg"],
                    "elevator_off_deg":a["elevator_actual_deg"],"elevator_on_deg":b["elevator_actual_deg"]})
    if diverge:
        write(root/"OpenLoopDivergence.csv",list(diverge[0]),diverge)
    return Counter(r["status"] for r in summary)

def regressions(root):
    accepted=root.parent
    specs=[
        ("DeterminismComparison",root/"Final",root/"RepeatFinal",lambda p: p.suffix==".csv"),
        ("HistoricalReproductionFiles",accepted/"AirbusFlareValidation_20261228_195749_287"/"Final",root/"Before",lambda p: True),
        ("A320FlareRegression",root/"Before",root/"FlareRegression",lambda p: p.name.startswith("A320_")),
        ("DisabledFlareRegression",root/"Before",root/"FlareRegression",lambda p: p.stem.endswith("_Off")),
        ("AutomaticTrimRegression",accepted/"AirbusTrimPhaseValidation_20261228_193214_819"/"Final",root/"TrimRegression",lambda p: True),
        ("AileronSchedulingRegression",accepted/"A380IndependentAileronScheduling_20261228_203254_111"/"FinalResults",root/"AileronRegression",lambda p: True),
        ("AlphaProtectionRegression",accepted/"A380IndependentAileronScheduling_20261228_203254_111"/"Regression"/"automatic-trim",root/"ForcedLoadRegression",lambda p: "Alpha" in p.name or "Load" in p.name),
        ("DirectModeRegression",accepted/"A380IndependentAileronScheduling_20261228_203254_111"/"FinalResults",root/"AileronRegression",lambda p: "_Direct_" in p.name),
        ("CrossAircraftRegression",accepted/"A380IndependentAileronScheduling_20261228_203254_111"/"Before"/"ground",root/"GroundRegression",lambda p: p.name.startswith("SR22_")),
    ]
    result={}
    for table, old, new, select in specs:
        rows=[{"file":str(path),"status":status} for path,status in compare(old,new) if select(Path(path))]
        write(root/(table+".csv"),["file","status"],rows)
        result[table]=dict(Counter(r["status"] for r in rows))
    return result

def package(root, review_only=False):
    exclusions={"ArchiveVerification.json","FullArchiveManifest.json","ReviewArchiveManifest.json"}
    failures={r["test"] for r in read(root/"TestManifest.csv") if r["status"]!="Completed"}
    all_paths={p.relative_to(root) for p in root.rglob("*") if p.is_file() and p.name not in exclusions
               and p.suffix not in {".obj",".exe",".pdb",".rsp"} and "settings" not in p.parts
               and p.relative_to(root).parts[0] not in {"Results","Repeat"}}
    def review(p):
        if p.parts[0] not in ("Final","RepeatFinal","Before","AileronRegression","FlareRegression","TrimRegression",
                              "ForcedLoadRegression","GroundRegression","Visual"):
            return True
        if p.parts[0]=="Visual":
            return len(p.parts)>2 and p.parts[1] in {"Heathrow","Side"} and p.suffix.lower()!=".mp4"
        if p.parts[0]!="Final":
            return len(p.parts)==2 and ".bin" not in p.name
        if ".bin" in p.name:
            return False
        return "Telemetry" not in p.parts or p.stem in failures or p.stem in {
            "A380_350000_Historical_Off","A380_350000_Historical_On","A380_350000_OpenLoop_On",
            "A380_500000_Historical_On","A380_350000_Bounce_On","A380_350000_GoAfterMain_On",
        }
    results=[]
    archives=[("_Review",{p for p in all_paths if review(p)})]
    if not review_only:
        archives.append(("",all_paths))
    for suffix, paths in archives:
        items={p.as_posix():{"bytes":(root/p).stat().st_size,"sha256":digest(root/p)} for p in sorted(paths)}
        inventory="ReviewArchiveManifest.json" if suffix else "FullArchiveManifest.json"
        manifest=json.dumps({"entries":items,"file_count":len(items)+1,"omitted":sorted(str(p) for p in all_paths-paths)},indent=2)
        (root/inventory).write_text(manifest,encoding="utf-8")
        archive=root.with_name(root.name+suffix+".zip")
        pending=archive.with_suffix(".zip.partial")
        with ZipFile(pending,"w",ZIP_DEFLATED,compresslevel=2) as output:
            for p in sorted(paths):
                output.write(root/p,p.as_posix())
            output.writestr(inventory,manifest)
        with ZipFile(pending) as source:
            if source.testzip() or set(source.namelist())!=set(items)|{inventory}:
                raise RuntimeError("Archive CRC or entry mismatch")
            manifest_read=json.loads(source.read(inventory))
            if manifest_read["entries"]!=items or manifest_read["file_count"]!=len(source.namelist()):
                raise RuntimeError("Archive manifest mismatch")
            for p, expected in items.items():
                with source.open(p) as file:
                    if source.getinfo(p).file_size!=expected["bytes"] or hashlib.file_digest(file,"sha256").hexdigest()!=expected["sha256"]:
                        raise RuntimeError("Archive content mismatch for "+p)
        pending.replace(archive)
        result={"path":str(archive),"bytes":archive.stat().st_size,"entries":len(items)+1,"CRC_SHA256":"verified"}
        results.append(result)
        print(json.dumps(result),flush=True)
    verification=root/"ArchiveVerification.json"
    if review_only and verification.is_file():
        results.extend(r for r in json.loads(verification.read_text(encoding="utf-8"))
                       if not r["path"].endswith("_Review.zip"))
    verification.write_text(json.dumps(results,indent=2),encoding="utf-8")

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--package", action="store_true")
    parser.add_argument("--review-only", action="store_true", help="Refresh only the review archive")
    args=parser.parse_args()
    root=args.root.resolve()
    if args.package or args.review_only:
        package(root, args.review_only)
    else:
        result={"status":summarize(root),"regression":regressions(root)}
        (root/"NumericalSummary.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
        print(json.dumps(result,indent=2))

if __name__=="__main__":
    main()
