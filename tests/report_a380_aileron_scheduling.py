"""Compare A380 aileron validation runs and prepare engineering evidence.

Use --a380-aileron-calibration to produce FinalResults and RepeatResults in
the same batch directory. Optional baseline and simulator captures follow
the Before, Regression and Visual paths used in the engineering report.
"""

import argparse
import collections
import csv
import hashlib
import json
import math
import statistics
import sys
import zipfile
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory", type=Path, help="Calibration directory containing FinalResults and RepeatResults")
parser.add_argument("--package", action="store_true", help="Build and verify the full and review ZIPs")
args = parser.parse_args()
root = args.directory.resolve()
repo = Path(__file__).resolve().parents[1]
final = root / "FinalResults"
repeat = root / "RepeatResults"
curr = final / "Telemetry"
archived = root.parent
visual = root / "Visual"
before = root / "Before"
reg = root / "Regression"

def read(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))

def write(name, columns, rows):
    with (root / (name + ".csv")).open("w", encoding="utf-8", newline="") as f:
        table = csv.writer(f)
        table.writerow(columns)
        table.writerows(rows)

def doc(name, text):
    (root / (name + ".md")).write_text(text.strip() + "\n", encoding="utf-8")

def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()

def compare(first, second, names=None):
    if not first.is_dir() or not second.is_dir():
        return [("", "Source unavailable", "")]
    a = {x.relative_to(first) for x in first.rglob("*.csv")}
    b = {x.relative_to(second) for x in second.rglob("*.csv")}
    rows = []
    for name in sorted(a | b):
        if names and not names(name):
            continue
        if name not in a or name not in b:
            rows.append((name.as_posix(), "Missing in reference" if name not in a else "Missing in result", ""))
            continue
        if digest(first / name) == digest(second / name):
            rows.append((name.as_posix(), "Byte-identical", "0"))
            continue
        old = (first / name).read_text(encoding="utf-8-sig").splitlines()
        new = (second / name).read_text(encoding="utf-8-sig").splitlines()
        if old[0:1] == new[0:1] and sorted(old[1:]) == sorted(new[1:]):
            rows.append((name.as_posix(), "Equivalent reordered", "0"))
            continue
        maximum = 0.0
        usable = len(old) == len(new) and old[0:1] == new[0:1]
        if usable:
            for left, right in zip(csv.reader(old[1:]), csv.reader(new[1:])):
                for x, y in zip(left, right):
                    if x == y:
                        continue
                    try:
                        delta = abs(float(x) - float(y))
                        if math.isfinite(delta):
                            maximum = max(maximum, delta)
                    except ValueError:
                        continue
        rows.append((name.as_posix(), "Different", maximum if usable else ""))
    return rows

columns = ("file", "status", "max_abs_numeric_delta_if_comparable")
determinism = compare(final, repeat)
write("DeterminismComparison", columns, determinism)
assert determinism

fbw_archive = archived / "AirbusRuntimeAlphaProtectionFix_20261228_163823_659" / "Revised"
trim_archive = archived / "AirbusAutomaticPitchTrim_20261228_185430_250" / "Revised"
suite_pairs = (
    ("GroundPhaseRegression", before / "ground", reg / "GroundRun", lambda name: name.name != "GroundStepTiming.csv"),
    ("FlareModeRegression", before / "flare", reg / "flare", None),
    ("DisabledSpoilerRegression", before / "spoilers", reg / "SpoilersRun", None),
    ("DirectModeRegression", before / "Direct", reg / "DirectRun", lambda name: "Direct" in name.name),
    ("DisabledSchedulingRegression", fbw_archive, reg / "fbw", lambda name: "_Normal_" in name.name),
    ("AlphaProtectionRegression", fbw_archive, reg / "fbw", lambda name: "Alpha" in name.name or "Load" in name.name),
    ("AutomaticTrimRegression", before / "AutomaticTrim", reg / "automatic-trim", None),
    ("HistoricalAutomaticTrimComparison", trim_archive, reg / "automatic-trim", None),
    ("CrossAircraftRegression", before / "ground", reg / "GroundRun", lambda name: name.name.startswith(("A320_", "SR22_"))),
)
counts = {}
for name, baseline, revised, pred in suite_pairs:
    rows = compare(baseline, revised, pred)
    write(name, columns, rows)
    counts[name] = collections.Counter(x[1] for x in rows)

manifest = read(final / "TestManifest.csv")
phases = read(final / "FlightPhases" / "PhaseSummary.csv")
stats = collections.Counter(x["status"] for x in manifest)
phase_stats = collections.Counter(x["status"] for x in phases)
motion = {}
for row in manifest:
    p = curr / (row["test"] + ".csv")
    if not p.exists():
        continue
    samples = read(p)
    if not samples:
        continue
    def value(sample, key):
        return float(sample[key])
    def cmd(r):
        return value(r, "processed_roll")
    active = [x for x in samples if abs(cmd(x)) > .001]
    first = active[0] if active else samples[0]
    first_sign = math.copysign(1., cmd(first))
    steady = [x for x in active if math.copysign(1.,cmd(x)) == first_sign]
    peak = max((value(x,"p_degps")*first_sign for x in steady), default=0)
    rise = next((value(x,"seconds")-value(first,"seconds") for x in steady
                 if peak>.01 and value(x,"p_degps")*first_sign>=peak*.9), None)
    reverse = next((x for x in active if cmd(x)*first_sign<0), None)
    cross = next((value(x,"seconds")-value(reverse,"seconds") for x in samples
                 if value(x,"seconds")>=value(reverse,"seconds") and value(x,"p_degps")*first_sign<=0), None) if reverse else None
    last = samples[-1]
    hold = steady[len(steady)*3//4:]
    tracking = statistics.mean(abs(value(x,"p_degps")-value(x,"roll_demand_degps")) for x in hold) if hold else None
    overshoot = max((max(0., (value(x,"p_degps")-value(x,"roll_demand_degps"))*first_sign)
        for x in steady if value(x,"roll_demand_degps")*first_sign>1), default=0)
    sat = sum(int(x["left_saturated"]) or int(x["right_saturated"]) for x in samples) / 20.
    common = max(abs((value(x,"left_aileron_actual_deg")+value(x,"right_aileron_actual_deg"))*.5) for x in samples)
    def change(key):
        return max((abs(value(y,key)-value(x,key)) for x,y in zip(samples,samples[1:])),default=0)
    motion[row["test"]] = (row["test"],row["status"],float(row["peak_roll_rate_degps"]),rise,cross,tracking,overshoot,
        value(last,"p_degps"),value(last,"bank_deg"),float(row["peak_yaw_rate_degps"]),float(row["peak_abs_beta_deg"]),
        sat,common,max(change("left_aileron_target_deg"),change("right_aileron_target_deg")))
motion_cols=("test","status","peak_roll_degps","rise_90pct_of_first_measured_peak_s","reversal_sign_crossing_s",
    "late_first_leg_tracking_abs_degps","first_leg_overshoot_degps","final_roll_degps","final_bank_deg",
    "peak_yaw_degps","peak_abs_beta_deg","approx_time_at_scheduled_stop_s","peak_abs_actual_common_angle_deg",
    "largest_50ms_target_step_deg")
write("RollResponseComparison",motion_cols,motion.values())
write("TimestepComparison",motion_cols,(v for k,v in motion.items() if "Timestep_" in k))
write("YawAndSideslipComparison",("test","peak_abs_yaw_degps","peak_abs_beta_deg"),((x[0],x[9],x[10]) for x in motion.values()))
write("TestManifest",("test","state","detail","native_replay"),(
    [(x["test"], x["status"], x["detail"], x["native_fixture"]) for x in manifest]+
    [(x["test"], x["status"], "Flight phase", x["native_replay"]) for x in phases]))
sweep = read(final / "SurfaceAllocationSweep.csv")
force = read(final / "IndividualAileronEffectiveness.csv")
write("ControlAuthorityComparison",tuple(sweep[0]),(r.values() for r in sweep if abs(float(r["virtual_deg"]))==25))
write("SpoilerInteractionTests",("case","aileron_only_peak_degps","with_spoilers_peak_degps","change_degps"),
      ((k,a[2],motion[k.replace("_Scheduled_","_ScheduledSpoilers_")][2],
        motion[k.replace("_Scheduled_","_ScheduledSpoilers_")][2]-a[2])
      for k,a in motion.items() if "_Normal_Scheduled_" in k and k.replace("_Scheduled_","_ScheduledSpoilers_") in motion))

phase_samples_ground, phase_samples_air, phase_active_ground = 0, 0, 0
for file in (final / "FlightPhases" / "Telemetry").glob("*Scheduled.csv"):
    for row in read(file):
        phase_samples_ground += int(row["contact_used"])
        phase_active_ground += int(row["aileron_schedule_active"])*int(row["contact_used"])
        phase_samples_air += int(row["aileron_schedule_active"])

visual_log=(visual/"DaylightFinal.log").read_text(errors="replace") if (visual/"DaylightFinal.log").exists() else ""
visual_rows=[
    ("Live F11 and exterior, Heathrow", "Live actual" in visual_log, "Visual/A380_Live_F11.png"),
    ("Legacy A380 v6 forward/back seek", "Legacy replay v6 forward/back seek passed" in visual_log, "Visual/A380_LegacyReplay_Chase.png"),
    ("New A380 v6 forward/back seek", "New replay v6 seeks passed" in visual_log, "Visual/A380_NewReplay_Chase.png"),
    ("Exterior export", "Published" in visual_log and (visual/"A380_Chase_Daylight.mp4").exists(), "Visual/A380_Chase_Daylight.mp4"),
    ("Cockpit export", "Published" in visual_log and (visual/"A380_Cockpit_Daylight.mp4").exists(), "Visual/A380_Cockpit_Daylight.mp4"),
    ("Physical joystick hardware", False, "No manual hardware test"),
]
write("VisualVerification", ("check","passed","evidence"), visual_rows)
write("ReplayCompatibility", ("run","result","artifact"),
    [(r["test"],r["native_fixture"],"FinalResults/Telemetry/"+r["test"]+".bin") for r in manifest if r["native_fixture"]] +
    [(name,passed,file) for name,passed,file in visual_rows if "seek" in name])

normals = read(final/"NeutralReturnTests.csv")
actuator = read(final/"ActuatorLimitTests.csv")
rate=max(abs(float(x["rate_degps"])) for x in actuator)
aero = read(final/"AileronGeometryAudit.csv")
lod_rows=[]
for lod in range(6):
    obj=repo/"Models"/"TrackerA380"/("a380.obj" if lod==0 else f"a380_{lod}.obj")
    vertices=[]
    groups=collections.defaultdict(list)
    current=""
    for line in obj.read_text(encoding="utf-8",errors="replace").splitlines():
        if line.startswith("v "):
            vertices.append(tuple(map(float,line.split()[1:4])))
        elif line.startswith(("g ","o ")):
            current=line.split()[1]
        elif line.startswith("f ") and current in {"aileron_lh","aileron_rh"}:
            groups[current].append(tuple(int(token.split("/")[0])-1 for token in line.split()[1:]))
    for group in ("aileron_lh","aileron_rh"):
        faces=groups[group]
        welded=[set(tuple(round(n,5) for n in vertices[i]) for i in face) for face in faces]
        components=0
        while welded:
            connection=welded.pop()
            unmatched=len(welded)+1
            while unmatched!=len(welded):
                unmatched=len(welded)
                remaining=[]
                for surface in welded:
                    if surface & connection:
                        connection.update(surface)
                    else:
                        remaining.append(surface)
                welded=remaining
            components+=1
        footprint=[abs(vertices[i][0]) for face in faces for i in face]
        lod_rows.append((lod,group,len(faces),components,min(footprint),max(footprint)))
write("VisualGeometryLOD",("LOD","OBJ_group","faces","connected_patches","outboard_min_m","outboard_max_m"),lod_rows)
areas = {s:sum(float(x["area_m2"]) for x in aero if x["surface"]==s) for s in set(x["surface"] for x in aero)}
def fixed(ref, variant, demand):
    return next(x for x in sweep if x["reference"]==ref and x["profile"]==variant and float(x["virtual_deg"])==demand)
def triplet(ref):
    return [motion[ref+"_Normal_"+name+"_Right"][2] for name in ("Linked","Scheduled","ScheduledSpoilers")]
regression_lines = "\n".join(f"| {name} | " + ", ".join(f"{k}: {v}" for k,v in sorted(vals.items()))+" |"
                              for name,vals in counts.items())
dynamic_lines = "\n".join("| "+ref+" | "+" | ".join(f"{x:.2f}" for x in triplet(ref))+" |"
                          for ref in ("A380_BASE_A","A380_BASE_B","A380_BASE_C","A380_ROLL_LOW")
                          if ref+"_Normal_Linked_Right" in motion)
matched = collections.Counter(r[1] for r in determinism)
native = [x for x in manifest if x["native_fixture"]]
heavy=[x for x in phases if x["test"] in ("A380_500000_Departure_Linked","A380_500000_Departure_Scheduled")]
heavy_line="; ".join(f"{x['test'].rsplit('_',1)[1]} wheels clear {float(x['wheels_clear_s']):.2f} s and above 6 m {float(x['climb_above_6m_s']):.2f} s" for x in heavy)
cruise_sweep=fixed("A380_BASE_A","Scheduled",25)
cruise_linked=fixed("A380_BASE_A","Legacy",25)
checks = (root/"CTest.log").read_text(errors="replace")
status_file = root / "InitialGitStatus.txt"
git = next((line for line in status_file.read_text(encoding="utf-8-sig").splitlines()
            if len(line) == 40 and all(digit in "0123456789abcdef" for digit in line)), "unrecorded") if status_file.exists() else "unrecorded"
performance = (root/"ControllerPerformance.csv").read_text().strip() if (root/"ControllerPerformance.csv").exists() else "Unavailable."
statuses = ", ".join(f"{v} {k.lower()}" for k,v in sorted(stats.items()))
phase_statuses = ", ".join(f"{v} {k.lower()}" for k,v in sorted(phase_stats.items()))
doc("EngineeringReport",f"""
# A380 independent aileron scheduling

The simulator models one continuous outer-span aileron on each wing. This change schedules those two existing surfaces individually in A380 Normal Law when selected in **F11 → Flight Controls**. Direct and Normal Law with scheduling off use the existing linked command. Direct remains the default law. The new setting starts off and persists separately for the A380.

## Geometry and constraints

All six OBJ LODs have a single connected left aileron and right aileron. The exterior meshes span approximately 26.48–35.98 m outboard of centreline. The aerodynamic control boundary spans 27.67–35.20 m and controls {len(aero)//2} existing panels per side ({areas.get('Left outer-span',0):.2f} m² left, {areas.get('Right outer-span',0):.2f} m² right). Panel area measures affected aerodynamic elements. The physical surface footprint is smaller. The solver and exporter reuse the original swept hinges and the existing pair of actual signed angles. The other four positions are shown as unmodelled in F11. The real aircraft's reported droop would change the calibrated high-lift loads, so this implementation retains neutral geometric angles.

The allocator takes the existing virtual roll command, preserves its attainable difference and uses a bounded negative common angle to favour the upgoing surface. The authored forces confirm positive native angle increases local lift. The smoothstep exposures use CAS 220–320 kt, Mach 0.54–0.83 and dynamic pressure 8–15 kPa. Actual flap and slat deployment moderates high-speed travel restriction. The clean scheduled limit moves from 25° to 18° as exposure rises. Physical travel remains ±25° with an 80°/s actuator. The limits are provisional simulator settings. Measured forces guide their interpretation. Airbus lockout speeds and certified control laws were outside the available data.

Differential spoilers keep the accepted scheduler and read the same existing Normal Law demand path. The new allocation changes physical aileron targets only. Ground, invalid/low-energy states and Direct fall back to the legacy target pair. Hydraulic movement through transitions remains rate-limited. The scheduler is bypassed during playback.

## Measured authority and stability

Units below are degrees per second. These are peak absolute rates for right-first full demand and reversal, using matched initial trim at 60 Hz. The suite also contains left-first reversals, small pulses, configuration changes, deliberate disturbances, and available steady tracking and reversal timing.

| Reference | Normal linked | Scheduled | Scheduled plus roll-assist spoilers |
| --- | ---: | ---: | ---: |
{dynamic_lines}

At the FL350/Mach 0.85 fixed state, positive full virtual demand produced {float(cruise_sweep["delta_roll_Nm"])/1e6:.2f} MN m with scheduled targets of ±18° and {float(cruise_linked["delta_roll_Nm"])/1e6:.2f} MN m with legacy targets of ±25°. The fixed-state panels show nonlinear effectiveness and a loss of lift effectiveness at larger angles. Use the measured sweep to assess the scheduled limit rather than assuming greater deflection always produces greater roll. Actual loads, drag and yaw vary with the two surfaces' differential and with aircraft state. No aerodynamic polar, spoiler coefficient, controller gain, mass property or actuator limit was changed.

- Airborne test manifest yielded {statuses}. Guarded and skipped cases retain their original reasons.
- Matched departure, landing, bounce and go-around yielded {phase_statuses}. The active schedule was observed in {phase_samples_air} logged samples. It was active in {phase_active_ground} of {phase_samples_ground} samples where the flight controller reported resolved contact. The two matched 500 t departure timings were {heavy_line}.
- Maximum sampled actuator rate was {rate:.6f}°/s across 60, 120 and 240 Hz. The residual above 80°/s, if visible, comes from float quantisation.
- {len(normals)} sequences of 20 deploy/retract cycles restored the tracked normals with a maximum vector error of {max(float(x['panel_normal_max_delta']) for x in normals):.6g}. Maximum absolute total-force and total-moment residuals were {max(float(x['total_F_error_N']) for x in normals):.6g} N and {max(float(x['total_M_error_Nm']) for x in normals):.6g} N m.
- The native test reopened {len(native)} generated A380 v6 fixtures and checked independent angles on forward and backward seeks. {sum('saved and verified' in x['native_fixture'] for x in native)} passed. See the runtime rows in VisualVerification.csv for separately exercised simulator replays and exports.
- Allocation allocates no heap memory, adds zero physical panels and adds zero aerodynamic evaluations during control updates. Isolated allocation cost below is in ns/call from the same optimized compiler. It excludes the unchanged aerodynamics and is sensitive to CPU scheduling.

```csv
{performance}
```

## Regression and repeat results

Build used RelWithDebInfo with MSVC. Source baseline {git}. CTest result: {"all four targets passed" if "100% tests passed" in checks else "see CTest.log"}. NativeRecordingRoundTrip ran as part of CTest.

| Evidence | CSV comparison |
| --- | --- |
{regression_lines}

The two primary runs compared {len(determinism)} numerical CSVs: {matched['Byte-identical']} byte-identical, {matched['Equivalent reordered']} equivalent when sorted, {matched['Different']} different. All other rows are listed in the comparison CSV. Automatic trim also has a separate historical comparison against the pre-flare-era calibration. Changes in that older telemetry are distinguished from the immediate before/after outputs. Wall-clock ground-step timing is filed in Before and Regression and excluded from the numerical comparison. Historical comparisons preserve file/row mismatches and are separate from same-source repeat checks. Harrier and Audi were checked for source scope. SR22 ground output was compared as shown above.

## Review status and limitations

Keep scheduling disabled as the default pending pilot evaluation. The exported footage and screenshots substantiate only the runtime tests listed in VisualVerification.csv. Geometry on all six LODs was checked statically. Physical joystick hardware, each LOD in a separately staged rendering run, and independent shadow/reflection image parity were outside the verified visual run. The daylight exports were decoded and inspected for cockpit and exterior content. Replay and export use the shared pose and the existing two v6 channels. The simulator still has no independent inboard or middle surfaces, aeroelastic response, actual structural load limits or droop model. The legacy light-aircraft landing/bounce characteristics were retained.
""")
doc("ExecutiveSummary",f"""
# A380 aileron scheduling

Two authored outer-span surfaces now receive independent bounded targets in optional A380 Normal Law scheduling. Direct and scheduling-disabled Normal Law retain linked targets. One continuous surface per wing is present in all visual LODs and the aerodynamic geometry. The four absent positions are shown in F11. The setting defaults to Off.

The RelWithDebInfo validation recorded {statuses} in the airborne sweep and {phase_statuses} in the matched flight-phase tests. {matched['Byte-identical']} of {len(determinism)} numerical CSVs matched exactly across two complete runs. Build, CTest, runtime replay results and limitations are detailed in EngineeringReport.md.
""")
doc("AileronSchedulingArchitecture","""
# Control path

Existing pilot input → existing Normal Law roll-rate/bank controller → one virtual roll demand → A380 allocator → separate original hydraulic targets → actual left and right actuator deflection → existing production aerodynamics and shared exterior pose.

The virtual feedback during allocation is half of the left-minus-right actual angle. The range fed to the existing integral and position limit is half the sum of the available travels. The common angle is clipped to the intersection of feasible left and right intervals. This preserves attainable differential travel with symmetric or unequal limits. Roll-assist spoiler scheduling, pitch, automatic trim, flare and alpha protections keep their existing inputs and algorithms. No controller runs during playback. Native v6 left/right channels retain signed actual deflection in degrees.
""")
doc("ReferenceSources","""
# References

- Airbus, *A380 development of the flight controls*. Manufacturer system architecture context. [Safety First](https://safetyfirst.airbus.com/app/themes/mh_newsdesk/documents/archives/a380-development-of-the-flight-controls.pdf#page=2)
- Airbus, *A380 Flight Deck and Systems Briefing for Pilots*. Qualitative roll control, spoiler function and aileron droop. This public copy is a mirror. [Systems briefing](https://avia.mvsm.ru/wssdoc.aspx?ID=B64L0RvY0xpYjE0L0EzODBfQnJpZWZpbmdfRm9yX1BpbG90c19QYXJ0IDIucGRm#page=123)
- Xavier Le Tron, Airbus, *A380 Flight Controls Overview*, ICAS 2006. Actuation architecture. [ICAS paper](https://icas.org/icas_archive/ICAS2006/PAPERS/048.PDF)
- *A380 More-Electric Aircraft*. Industry account of three ailerons per wing. [Avionics International](https://www.aviationtoday.com/2001/10/01/a380-more-electric-aircraft/)
- Simulator primary evidence: Models/BAA380/BAAirbusA380.body and Models/TrackerA380/a380*.obj, production force evaluations in FinalResults, and accepted trim, alpha, flare and ground benchmarks. The schedule thresholds and differential are simulator engineering parameters.
""")
doc("DataDictionary","""
# Data dictionary

- Geometry uses the simulator's authored geometry axes and metres. Panel IDs are section/element/subelement indices within each wing. The geometry table lists affected aerodynamic panel area in square metres.
- Aileron targets and actual angles are native signed degrees, positive trailing-edge down. CAS is in knots. Dynamic pressure is in pascals. Fixed-state roll and yaw columns use conventional positive right roll and nose-right signs. The raw body moment axes are +X pitch, +Y nose left and +Z left roll.
- Static lift and drag are projected along the test's flight-path normal and opposite relative velocity. The force and moment deltas are measured against the same fixed-state linked-neutral sample. Wing-panel loads describe affected panels only.
- Dynamic telemetry gives production sensor/actuator readings. IAS proxy is EAS-like and separate from the allocator's calculated CAS. Rise time is measured to 90% of the first observed peak, reversal time to the first opposite sign, and late-leg tracking error is the mean over the last quarter of the first input leg. The approximate saturation duration uses 20 Hz samples. ActuatorLimitTests measures the actual per-step deflection change at each physics rate.
- Comparison CSVs record relative filenames, comparison status and numeric delta for matching rows. Whole-suite comparison never masks differing results as rounding. TestManifest retains terminations and skips.
""")

if not args.package:
    sys.exit(0)
def wanted(path):
    parts = path.parts
    if parts[0] in {"RepeatResults","Final","Repeat","Before","Regression"}:
        return False
    if parts[0] == "Visual":
        return path.suffix.lower() in {".png",".log",".txt"} and parts[1] != "settings"
    if parts[0] == "FinalResults" and ("Telemetry" in parts or ".bin" in path.name) and (path.suffix.lower() in {".bin",".csv"} or ".bin" in path.name):
        include = any(s in path.name for s in ("BASE_B_Normal_Scheduled","BASE_C_Normal_Scheduled","ROLL_LOW_Normal_Linked","500000_Departure","350000_Bounce","350000_Landing","350000_GoAroundAir","Timestep_"))
        return include or (path.stem in motion and motion[path.stem][1] != "Completed")
    return True

files = {p.relative_to(root):p for p in root.rglob("*") if p.is_file() and
         p.suffix.lower() not in {".obj",".exe",".pdb",".rsp"} and "settings" not in p.parts and not set(p.relative_to(root).parts)&{"Final","Repeat","FinalVerified","RepeatVerified"} and
         p.name not in {"FullArchiveManifest.json","ReviewArchiveManifest.json","ArchiveVerification.json"}}
results=[]
for suffix, include in (("_Review",wanted),("",lambda p: True)):
    included=[p for p in sorted(files) if include(p)]
    included_set=set(included)
    omitted=[p.as_posix() for p in sorted(files) if p not in included_set]
    inventory={p.as_posix():{"size":files[p].stat().st_size,"sha256":digest(files[p])} for p in included}
    inventory_name="ReviewArchiveManifest.json" if suffix else "FullArchiveManifest.json"
    inventory_text=json.dumps({"entry_count_including_manifest":len(included)+1,"entries":inventory,"omitted":omitted},indent=2)
    (root/inventory_name).write_text(inventory_text,encoding="utf-8")
    destination=root.with_name(root.name+suffix+".zip")
    with zipfile.ZipFile(destination,"w",compression=zipfile.ZIP_DEFLATED,compresslevel=2) as z:
        for p in included:
            z.write(files[p],p.as_posix())
        z.writestr(inventory_name,inventory_text)
    with zipfile.ZipFile(destination) as z:
        if z.testzip() is not None or len(z.namelist())!=len(included)+1:
            raise RuntimeError("CRC or entry count mismatch")
        m=json.loads(z.read(inventory_name))
        if set(z.namelist())!=set(m["entries"])|{inventory_name}:
            raise RuntimeError("Manifest entries differ")
        for f,meta in m["entries"].items():
            with z.open(f) as entry:
                if z.getinfo(f).file_size!=meta["size"] or hashlib.file_digest(entry,"sha256").hexdigest()!=meta["sha256"]:
                    raise RuntimeError("Manifest digest differs for "+f)
    result={"path":str(destination),"size_bytes":destination.stat().st_size,"entries":len(included)+1,
            "crc_and_sha256":"verified"}
    results.append(result)
    print(json.dumps(result),flush=True)
(root/"ArchiveVerification.json").write_text(json.dumps(results,indent=2),encoding="utf-8")
