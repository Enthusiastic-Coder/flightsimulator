"""Compare paired --airbus-trim-phases runs and verify an optional review ZIP.

Put the final run in ROOT/Final and its repeat in ROOT/FinalRepeat.
Pass the accepted A320 lateral calibration directory as HISTORICAL.
ROOT/Pilot and ROOT/VisualFinal are optional earlier and live evidence.
"""

import argparse
import csv
import hashlib
import json
import statistics
from collections import Counter
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("root", type=Path)
parser.add_argument("historical", type=Path)
parser.add_argument("--zip", action="store_true")
args = parser.parse_args()
root = args.root.resolve()


def records(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def table(name, fields, rows):
    with (root / (name + ".csv")).open("w", encoding="utf8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(rows)


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def peak(rows, key):
    return max((abs(float(r[key])) for r in rows), default=0.)


def mean(rows, key):
    return statistics.mean(float(r[key]) for r in rows)


def series(run, test):
    return records(root/run/"Telemetry"/(test+".csv"))


phase = {r["test"]:r for r in records(root/"Final"/"PhaseSummary.csv")}
paired = []
ground_audit = []
bounce_audit = []
for name, status in phase.items():
    if not name.endswith("_On") or "Idle_" in name:
        continue
    disabled = phase.get(name.removesuffix("_On")+"_Off")
    if not disabled:
        continue
    try:
        trace = series("Final", name)
        off = series("Final", disabled["test"])
    except FileNotFoundError:
        continue  # A rejected initial condition has a manifest row and no telemetry.
    if not trace or not off:
        continue
    t0 = float(status["first_main_s"])
    t1 = float(disabled["first_main_s"])
    touching = lambda rows,t: [x for x in rows if abs(float(x["seconds"])-t)<.20]
    near = [x for x in trace if float(x["centre_agl_m"])<15 and x["event"]!="Manual trim"]
    during = [x for x in trace if x["contact_used"]=="1"]
    after = [x for x in trace if x["contact_resolved"]=="1"]
    paired.append((name,disabled["status"],status["status"],disabled["rotation_s"],status["rotation_s"],
                   disabled["wheels_clear_s"],status["wheels_clear_s"],disabled["climb_above_6m_s"],
                   status["climb_above_6m_s"],t1,t0,disabled["first_nose_s"],status["first_nose_s"],
                   disabled["go_around_command_s"],status["go_around_command_s"],
                   max(float(x["pitch_deg"]) for x in off),max(float(x["pitch_deg"]) for x in trace),
                   peak(touching(off,t1),"net_pitch_Nm") if t1>1 else "",
                   peak(touching(trace,t0),"net_pitch_Nm") if t0>1 else "",
                   status["peak_loaded_actual_degps"],status["peak_auto_cmd_degps"],
                   status["manual_override_steps"],status["manual_latch_after_rearm_steps"]))
    ground_audit.append((name,int(status["contact_edges"]),int(status["contact_measurement_mismatch_steps"]),
                         status["peak_loaded_cmd_degps"],status["peak_below_15m_cmd_degps"],status["low_clearance_command_steps"],
                         peak(near,"auto_rate_degps"),peak(during,"auto_rate_degps"),peak(after,"auto_rate_degps"),
                         status["alpha_conflict_steps"],status["contact_loss_s"],status["recontact_s"]))
    if "_Bounce_" in name:
        pilot_path = root/"Pilot"/"Telemetry"/(name+".csv")
        before = records(pilot_path) if pilot_path.is_file() else []
        for kind,data in (("Before",before),("Revised",trace)):
            for x in data:
                if abs(float(x["auto_rate_degps"]))>1e-9 and float(x["centre_agl_m"])<15:
                    bounce_audit.append((name,kind,*(x[k] for k in ("seconds","centre_agl_m","auto_agl_m",
                                                                    "auto_rate_degps","auto_status","contact_used"))))
        bounce_audit.append((name,"Revised maximum","","","",peak(near,"auto_rate_degps"),"",""))
table("PairedPhaseComparison",
      ("case","status_off","status_on","rotation_off_s","rotation_on_s","wheel_clear_off_s","wheel_clear_on_s",
       "climb_off_s","climb_on_s","main_touch_off_s","main_touch_on_s","nose_touch_off_s","nose_touch_on_s",
       "go_cmd_off_s","go_cmd_on_s","max_pitch_off_deg","max_pitch_on_deg","touchdown_peak_Mx_off_Nm",
       "touchdown_peak_Mx_on_Nm","max_loaded_THS_actual_degps","max_auto_THS_command_degps",
       "manual_override_steps","manual_latch_after_rearm_steps"),paired)
table("ContactInterlockAudit",
      ("case","contact_edges","prior_step_contact_mismatches","peak_loaded_command_degps",
       "peak_below_15m_command_degps","below_15m_command_steps","sampled_below_15m_command_degps",
       "sampled_prior_loaded_command_degps","sampled_same_step_loaded_command_degps","alpha_conflict_steps",
       "contact_loss_s","recontact_s"),ground_audit)
table("ClearanceGateBeforeAfter",("case","stage","seconds","current_AGL_m","gate_AGL_m","THS_rate_degps",
                                  "auto_status","contact_used"),bounce_audit)

history = {r["case_id"]:r for r in records(args.historical/"ApproachIdleThrustComparison.csv")}
history_trim = {r["case_id"]:r for r in records(args.historical/"ApproachMatrixComparison.csv")}
archive_rows = []
for mass,speed,first in ((42800,120,2),(42800,130,8),(62500,145,80)):
    for index,config in enumerate((2,3,5)):
        key=f"A320_AP_{first+2*index:03d}"
        r=history[key]
        archive_rows.append((key,mass,speed,"FULL" if config==5 else config,r["after_status"],
            history_trim[key]["after_throttle_pct"],r["after_required_propulsive_along_N"],
            r["after_idle_thrust_N"],r["after_required_minus_idle_N"],history_trim[key]["after_drag_N"],
            history_trim[key]["after_gear_N"]))
table("AcceptedApproachExtract",("archived_case","mass_kg","IAS_proxy_kt","configuration","status","throttle_pct",
    "required_along_N","idle_thrust_magnitude_N","required_minus_idle_along_N","drag_N","gear_drag_N"),archive_rows)

live_path=root/"VisualFinal"/"LiveIdle.csv"
if not live_path.is_file():
    live_path=root/"Visual"/"LiveIdle.csv"
live=records(live_path) if live_path.is_file() else []
fixed={x["test"]:x for x in records(root/"Final"/"A320IdleFixedState.csv") if x["point"]=="Same state at steady idle"}
out=[]
for name,entry in fixed.items():
    runs=series("Final",name)
    window=[x for x in runs if 18<=float(x["seconds"])<=25]
    if not window:
        continue
    match=next((x for x in archive_rows if x[2]!=120 and str(x[1]) in name and f"CONF{x[3]}_" in name),None)
    mass=int(name.split("_")[1])
    config=3 if "CONF2" in name else 4 if "CONF3" in name else 5
    live_window=[x for x in live if float(x["mass_kg"])==mass and int(x["config"])==config and 18<=float(x["t_s"])<=25]
    delta_speed=float(window[-1]["IAS_proxy_kt"])-float(window[0]["IAS_proxy_kt"])
    g=mean(window,"gamma_deg")
    thrust=mean(window,"thrust_along_N")
    net=mean(window,"net_along_N")
    out.append((name,match[0] if match else "",entry["accepted_throttle_pct"],entry["thrust_along_N"],
                entry["drag_N"],entry["gravity_along_N"],entry["net_along_N"],
                delta_speed,g,thrust,net,mean(window,"engine1_N1_pct"),
                mean(live_window,"gamma_deg") if live_window and name.endswith("_On") else "",
                mean(live_window,"thrust_along_N") if live_window and name.endswith("_On") else "",
                mean(live_window,"net_along_N") if live_window and name.endswith("_On") else "",
                float(live_window[-1]["IAS_proxy_kt"])-float(live_window[0]["IAS_proxy_kt"]) if live_window and name.endswith("_On") else ""))
table("IdleApproachComparison",("test","accepted_case","accepted_throttle_pct","fixed_actual_idle_along_N",
    "fixed_aero_drag_N","fixed_gravity_along_N","fixed_idle_net_along_N","det_IAS_change_18_to_25_kt",
    "det_mean_gamma_deg","det_mean_thrust_along_N","det_mean_net_along_N","det_mean_N1_pct","live_mean_gamma_deg",
    "live_mean_thrust_along_N","live_mean_net_along_N","live_IAS_change_18_to_25_kt"),out)

def evidence(folder):
    return {p.relative_to(folder):p for p in folder.rglob("*") if p.is_file() and p.suffix in (".csv",".bin")}

left,right=map(evidence,(root/"Final",root/"FinalRepeat"))
diff=[]
for key in sorted(left.keys()|right.keys()):
    if key not in left or key not in right:
        status="Missing"
    else:
        status="Identical" if sha(left[key])==sha(right[key]) else "Different"
    diff.append((key.as_posix(),status))
table("Determinism",("file","status"),diff)
print(json.dumps({"run_statuses":Counter(r["status"] for r in phase.values()),
                  "determinism":Counter(r[1] for r in diff),"live_samples":len(live)},indent=2))
if not args.zip:
    raise SystemExit(0)

visuals={"A320_42800_Departure_On","A320_62500_Landing_On","A320_62500_GoAroundGround_On",
         "A380_350000_Departure_On","A380_500000_Landing_On","A380_500000_GoAroundAir_On"}
paths=[]
for p in sorted(root.rglob("*")):
    if not p.is_file() or p.name=="ArchiveManifest.json":
        continue
    rel=p.relative_to(root)
    if (rel.parts[0] in ("Revised","Repeat","FinalRepeat","Pilot","FirstCorrected") or rel.parts[0].startswith("PreManual")) and p.name not in ("PhaseSummary.csv","A320IdleFixedState.csv"):
        continue
    if (p.suffix==".bin" and p.stem not in visuals) or (p.name.endswith(".bin.json") and p.name[:-9] not in visuals):
        continue
    if p.suffix==".obj" or "settings" in rel.parts:
        continue
    paths.append((p,rel.as_posix()))
manifest={"entries":[{"path":n,"size":p.stat().st_size,"sha256":sha(p)} for p,n in paths],
          "note":"Final raw telemetry is complete. Selected BINs cover departure, landing and go-around for both aircraft. "
                 "Exploratory and repeat telemetry is retained locally; summaries and reference comparisons are included."}
payload=(json.dumps(manifest,indent=2)+"\n").encode()
(root/"ArchiveManifest.json").write_bytes(payload)
archive=root.with_name(root.name+"_Review.zip")
with ZipFile(archive,"w",ZIP_DEFLATED,compresslevel=5) as z:
    for p,n in paths:
        z.write(p,n)
    z.writestr("ArchiveManifest.json",payload)
with ZipFile(archive) as z:
    if z.testzip() or len(z.namelist())!=len(paths)+1 or z.read("ArchiveManifest.json")!=payload:
        raise RuntimeError("ZIP CRC/count/readback failed")
    for item in manifest["entries"]:
        with z.open(item["path"]) as stream:
            if (z.getinfo(item["path"]).file_size!=item["size"] or
                    hashlib.file_digest(stream,"sha256").hexdigest()!=item["sha256"]):
                raise RuntimeError(item["path"])
print(json.dumps({"archive":str(archive),"bytes":archive.stat().st_size,"entries":len(paths)+1,"verified":True},indent=2))
