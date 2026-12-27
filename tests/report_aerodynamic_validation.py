"""Summarise and verify the output of FlightSimulator --calibration-batch."""
import argparse
import csv
import json
import math
import subprocess
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

AIRCRAFT = {"A320": 90, "A380": 36, "SR22": 27}
AIRBUS = "https://safetyfirst.airbus.com/control-your-speed-during-descent-approach-and-landing/"
OPENAP = "https://raw.githubusercontent.com/junzis/openap/master/openap/data/dragpolar/a320.yml"
OPENAP_PAPER = "https://www.mdpi.com/2226-4310/7/8/104"
A380_BRIEF = "https://www.airbus.com/sites/g/files/jlcbta136/files/2025-01/airbus-a380-facts-and-figures-february-2022.pdf#page=3"
CIRRUS = "https://cirrusaircraft.com/wp-content/uploads/2025/05/2025-Show-Brochure.pdf#page=2"
VISUAL = "Visual review was not executed in the headless calibration runner."

def read(file):
    with file.open(encoding="utf-8-sig", newline="") as stream:
        result = list(csv.DictReader(stream, restval=""))
    if any(None in row for row in result):
        raise ValueError(f"Unexpected CSV field count in {file}")
    return result

def write(file, header, rows):
    with file.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)

def number(row, key):
    value = row.get(key)
    return float(value) if value else math.nan

def fmt(value, digits=1):
    return f"{value:.{digits}f}" if math.isfinite(value) else "—"

def value(row, key, digits=1):
    return fmt(number(row,key),digits)

def quantile_range(values, scale=1):
    values = [x*scale for x in values if math.isfinite(x)]
    return f"{min(values):.2f}–{max(values):.2f}" if values else "unavailable"

def clean_zero(rows):
    for a,b in zip(rows,rows[1:]):
        a_lift,b_lift=number(a,"CL"),number(b,"CL")
        if a_lift <= 0 <= b_lift and b_lift>a_lift:
            t=-a_lift/(b_lift-a_lift)
            return tuple(number(a,k)+t*(number(b,k)-number(a,k)) for k in ("AoA_deg","CD"))
    return math.nan,math.nan

def polar_summaries(folder):
    polars = defaultdict(list)
    for row in read(folder/"AerodynamicSweeps.csv"):
        if row["CL"]:
            polars[row["parent_case_id"]].append(row)
    result=[]
    for case,points in polars.items():
        points.sort(key=lambda row:number(row,"AoA_deg"))
        a0,drag0=clean_zero(points)
        peak=max(points,key=lambda row:number(row,"CL"))
        near0=[p for p in points if abs(number(p,"AoA_deg")-a0)<1.2]
        def slope(key):
            if len(near0)<2: return math.nan
            a,b=near0[0],near0[-1]
            return (number(b,key)-number(a,key))/(number(b,"AoA_deg")-number(a,"AoA_deg"))
        result.append((case,peak["config"],number(peak,"Mach"),number(peak,"mass_kg"),a0,drag0,
            slope("CL"),slope("Cm"),number(peak,"CL"),number(peak,"AoA_deg")))
    write(folder/"PolarSummary.csv",["case_id","configuration","Mach","mass_kg","zero_lift_AoA_deg","CD_at_zero_lift",
        "CL_per_deg_near_zero_lift","Cm_per_deg_near_zero_lift","sampled_peak_CL","sampled_peak_AoA_deg"],result)
    return result

def build_references(folder, name, baseline, polars):
    rows=[]
    if name=="A320":
        for row in baseline[:2]:
            cl,cd=number(row,"CL"),number(row,"CD")
            ref=.018+.039*cl**2
            drag=number(row,"lift_N")*ref/cl if cl else math.nan
            rows.append((row["case_id"],"Cruise total drag, clean","N",number(row,"drag_N"),drag,
                "OpenAP clean basic drag polar at measured CL; excludes wave corrections and is not a CFM56-5B4 thrust map",OPENAP))
        rows.append((name+"_REF_GEAR","Gear CD increment","coefficient","","0.017",
                     "OpenAP empirical comparison parameter; not an aircraft-specific certification value",OPENAP))
    elif name=="A380":
        rows.append((name+"_REF_CRUISE","Mach","Mach",baseline[0]["Mach"],"0.85",
                     "Airbus design cruise condition; no force/pitch target",A380_BRIEF))
    else:
        for case,conf,mach,mass,*_,cl,aoa in polars:
            if conf=="FULL" and "BASE_C" in case:
                alt=304.8
                temp=288.15-.0065*alt
                rho=101325*(temp/288.15)**5.2561/(287.05*temp)
                area=144.9*.09290304
                vs=math.sqrt(2*mass*9.80665/(rho*area*cl))*math.sqrt(rho/1.225)/.514444
                rows.append((case,"Full flap estimated stall speed","kt",vs,"60 KCAS",
                    "Simulator estimate at 1,600 kg and sampled approach polar; Cirrus G7+ brochure value uses its own test basis",CIRRUS))
        rows.append((name+"_REF_ENGINE","Continental IO-550-N rated power","hp",310,310,
            "Sea-level nameplate rating; compare operating-point shaft estimates in Engines.csv",CIRRUS))
    write(folder/"ReferenceComparisons.csv",["case_id","quantity","units","simulator","reference","scope","source"],rows)
    return rows

def report(out, visual, build):
    manifest=read(out/"TestManifest.csv")
    if len({r["case_id"] for r in manifest})!=len(manifest):
        raise ValueError("Duplicate test-case identifier in manifest")
    totals=Counter((r["aircraft"],r["suite"]) for r in manifest)
    expected={"Baseline dynamics":32,"Roll authority":30,"Stability derivatives":4}
    for name,count in AIRCRAFT.items():
        for suite,n in {"Baseline":4,"Approach matrix":count,"Roll reference":1,"Polar sweep":6 if name=="SR22" else 12,
                        "Idle dynamics":{"A320":7,"A380":3,"SR22":2}[name],**expected}.items():
            if totals[name,suite]!=n:
                raise ValueError(f"Manifest incomplete: {name} {suite} {totals[name,suite]}/{n}")
    if totals["A320","Existing A320 solver cross-check"]!=4:
        raise ValueError("Missing A320 solver cross-checks")
    lines=["# Deterministic aerodynamic validation","",
           f"Headless calibration, {build}. Numbers in this report are simulator measurements or labeled estimates.","",
           "## Completion","",
           "| Aircraft | Baselines | Approach matrix | Dynamic cases | Idle trajectories | Roll cases |",
           "| --- | --- | --- | --- | --- | --- |"]
    for name,count in AIRCRAFT.items():
        def tally(suite):
            r=[r for r in manifest if r["aircraft"]==name and r["suite"]==suite]
            return ", ".join(f"{v} {k.lower()}" for k,v in Counter(r["status"] for r in r).items())
        lines.append(f"| {name} | "+" | ".join(tally(s) for s in
            ("Baseline","Approach matrix","Baseline dynamics","Idle dynamics","Roll authority"))+" |")
    for name in AIRCRAFT:
        folder=out/name
        base=read(folder/"BaselineTrim.csv")
        matrix=read(folder/"ApproachMatrix.csv")
        app=read(folder/"ApproachIdleThrust.csv")
        forces=read(folder/"ForceBreakdown.csv")
        moments=read(folder/"MomentBreakdown.csv")
        engines=read(folder/"Engines.csv")
        dynamics=read(folder/"DynamicTestSummary.csv")
        roll=read(folder/"RollAuthority.csv")
        if len(base)!=4 or len(matrix)!=AIRCRAFT[name]:
            raise ValueError(f"Missing trim rows for {name}")
        totals_by_case=defaultdict(float)
        for engine in engines:
            if engine["state"] in ("Equilibrium","Candidate"):
                totals_by_case[engine["case_id"]]+=number(engine,"thrust_N")
        for case in base+matrix:
            if case["thrust_N"] and not math.isclose(number(case,"thrust_N"),totals_by_case[case["case_id"]],abs_tol=.001):
                raise ValueError(f"Engine thrust channels do not reconcile: {case['case_id']}")
        for row in dynamics+roll:
            if row["status"] in ("Completed","Terminated") and not (folder/(row["case_id"]+".csv")).exists():
                raise FileNotFoundError(row["case_id"])
        polars=polar_summaries(folder)
        references=build_references(folder,name,base,polars)
        lines += ["",f"## {name}","", "| Case | Result | Pitch ° | AoA ° | Trim ° | Elevator ° | Throttle % | Total thrust kN | L/D |",
            "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
        for row in base:
            drag=number(row,"drag_N")
            lift=number(row,"lift_N")
            ld=lift/drag if drag>0 else math.nan
            lines.append(f"| {row['case_id']} | {row['status']} | {value(row,'pitch_deg',2)} | {value(row,'aoa_deg',2)} | "
                         f"{value(row,'trim_deg',2)} | {value(row,'elevator_deg',2)} | {value(row,'throttle_pct',2)} | "
                         f"{fmt(number(row,'thrust_N')/1000,2)} | {fmt(ld,2)} |")
        if name=="SR22":
            lines += ["","The SR22 solves for sustained elevator. Its power-limited actuator disk produces positive axial thrust "
                      "at idle. Windmilling drag, torque/RPM feedback, a blade-pitch governor and slipstream are absent.",
                      "", "| Case | Thrust N | RPM | Estimated shaft hp |","| --- | ---: | ---: | ---: |"]
            for e in engines:
                if "_BASE_" in e["case_id"] and e["state"] in ("Equilibrium","Candidate"):
                    lines.append(f"| {e['case_id']} | {value(e,'thrust_N')} | {value(e,'RPM',0)} | {value(e,'estimated_shaft_hp')} |")
        candidates=[r for r in app if r["suite"]=="Approach matrix" and r["sample_basis"]]
        lines += ["", "Approach matrix classifications: "+", ".join(f"{n} {k}" for k,n in Counter(r["classification"] for r in candidates).items())+
                  (f", {len(matrix)-len(candidates)} without an evaluable sample." if len(candidates)!=len(matrix) else "."),
                  "", "| Case | Basis | Gravity along kN | Aero drag kN | Required along kN | Idle along kN | Required minus idle kN |",
                  "| --- | --- | ---: | ---: | ---: | ---: | ---: |"]
        for r in app:
            if r["suite"]=="Baseline":
                lines.append(f"| {r['case_id']} | {r['sample_basis']} | "+" | ".join(fmt(number(r,k)/1000,3) for k in
                    ("gravity_along_N","aero_drag_N","required_propulsive_along_N","idle_along_N","required_minus_idle_N"))+" |")
        paired=defaultdict(dict)
        for r in matrix:
            paired[(r["mass_kg"],r["speed"],r["configuration"])][r["gear_down"]]=r
        increments=[number(r["1"],"gear_N")-number(r["0"],"gear_N") for r in paired.values() if "1" in r and "0" in r]
        if increments:
            lines += ["",f"Paired extended-minus-retracted attributed gear drag across candidates: {quantile_range(increments,.001)} kN."]
        if name=="A320":
            cross=read(folder/"ExistingA320SolverCrossCheck.csv")
            lines += ["", "### Why some A320 approaches look close to idle", "",
                "| Mass t | Target IAS kt | Config | Lever % | Drag kN | Gravity kN | Required above idle kN |",
                "| ---: | ---: | --- | ---: | ---: | ---: | ---: |"]
            for row in candidates:
                mass=number(row,"mass_kg")
                if row["gear_down"]=="1" and number(row,"speed")=={42800:120,55000:130,62500:135}.get(mass):
                    lines.append(f"| {mass/1000:.1f} | {row['speed']} | {row['configuration']} | {value(row,'throttle_pct',2)} | "+
                        " | ".join(fmt(number(row,k)/1000,2) for k in
                        ("aero_drag_N","gravity_along_N","required_minus_idle_N"))+" |")
            below=[row for row in candidates if row["classification"].startswith("C")]
            lines += ["",
                f"{len(below)} matrix points had demand below settled idle while satisfying normal- and pitch-balance tolerances. "
                f"{sum(row['gear_down']=='1' for row in below)} had gear extended. The representative deployed-gear CONF 2 and CONF 3 cases "
                "still require thrust above idle. The small lever percentage on the light case reflects the nonlinear spool schedule.",
                "",
                "At idle the open-loop aircraft can descend more steeply while speeding up. Compare each idle trace with its "
                "equilibrium using flight-path angle and energy as well as airspeed.",
                "",
                "Gear drag is a small attributable term in these runs. Compare it with variant-specific data before changing it. "
                "No matched idle map for the exact CFM56 variant and conditions was obtained, so these tests do not establish excessive idle thrust. "
                "Compare flap settings at the same speed, mass and gear state, using the separate profile and induced terms.",
                "",
                "The existing A320 F11 solver was rerun for the four reference cases. Absolute differences from the batch were "+
                f"at most {max(abs(number(r,'batch_minus_existing_pitch_deg')) for r in cross):.3g}° in pitch and "+
                f"{max(abs(number(r,'batch_minus_existing_thrust_N')) for r in cross):.3g} N in total thrust. "
                "See ExistingA320SolverCrossCheck.csv. The historical approach figures quoted in the request "
                "are contextual observations and may have used a different model revision or configuration."]
        if name=="A380":
            lines += ["","The configured left/right strip counts are recorded in ModelParameters.csv. The differences below measure the complete simulated wing load asymmetry, "
                      "which includes the effect of different discretisation and geometry. They do not isolate a strip-count-only counterfactual.",
                      "", "| Case | Wing normal L−R kN | Wing drag L−R kN | Wing roll L+R kN m | Wing pitch L−R kN m | Wing wake Y L−R m/s | Tail normal L−R kN |",
                      "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
            for r in base:
                fs={q["component"]:q for q in forces if q["case_id"]==r["case_id"] and q["state"] in ("Equilibrium","Candidate")}
                ms={q["component"]:q for q in moments if q["case_id"]==r["case_id"] and q["state"] in ("Equilibrium","Candidate")}
                l,rt=fs.get("Left wing",{}),fs.get("Right wing",{})
                lm,rm=ms.get("Left wing",{}),ms.get("Right wing",{})
                vals=[(number(l,"normal_N")-number(rt,"normal_N"))/1000,(number(rt,"parallel_N")-number(l,"parallel_N"))/1000,
                    (number(lm,"roll_Mz_Nm")+number(rm,"roll_Mz_Nm"))/1000,
                    (number(lm,"pitch_Mx_Nm")-number(rm,"pitch_Mx_Nm"))/1000,
                    number(l,"avg_wake_y_mps")-number(rt,"avg_wake_y_mps"),
                    (number(fs.get("Left tail",{}),"normal_N")-number(fs.get("Right tail",{}),"normal_N"))/1000]
                lines.append(f"| {r['case_id']} | "+" | ".join(fmt(x,3) for x in vals)+" |")
            lines+=["","The A380 had strongly negative body pitch in both clean cruise and the configured approaches. "
                      "Check modeled wing incidence, the low-AoA polar and tail/downwash contribution before treating this as a trim-control defect."]
        lines += ["","Idle-turn-down results use genuine engine response, with no flight-path correction.","",
                  "| Case | Result | Seconds | Final IAS kt | Final path ° | Specific energy change J/kg |",
                  "| --- | --- | ---: | ---: | ---: | ---: |"]
        for r in dynamics:
            if r["disturbance"]=="ThrottleToIdle":
                lines.append(f"| {r['case_id']} | {r['status']} | {value(r,'seconds')} | {value(r,'final_IAS_kt')} | "
                             f"{value(r,'final_gamma_deg',2)} | {value(r,'energy_change_J_kg',0)} |")
        full_roll=[r for r in roll if abs(number(r,"processed_roll_fraction"))>=.999]
        lines += ["",f"Full-command roll cases reached their hydraulic target in {quantile_range([number(r,'seconds_to_target') for r in full_roll])} s "
                  f"where measurable. Peak measured roll-rate magnitude was {quantile_range([number(r,'peak_roll_rad_s') for r in full_roll],180/math.pi)} deg/s. "
                  "The telemetry records left/right target and actual values, wing load changes, rates, roll moments and coupled yaw. Bank-limited runs stop at 65°.",
                  "", "Baseline dynamic extrema, recoveries and resolved oscillation estimates are in DynamicTestSummary.csv. "
                  "Large lateral drift should be assessed separately from longitudinal convergence."]
        undisturbed=[r for r in dynamics if r["disturbance"]=="Undisturbed"]
        lines += ["",f"Undisturbed runs reached {quantile_range([number(r,'max_bank_deg') for r in undisturbed])}° "
                  "maximum bank depending on the reference. This drift occurred even though the reference longitudinal residuals were within tolerance."]
        lines += ["","Reference comparisons use the following data, with their stated assumptions."]
        for case,quantity,units,measured,ref,scope,link in references:
            lines.append(f"- {case} {quantity}, simulator {measured if isinstance(measured,str) else fmt(measured,2)} {units}, reference "
                         f"{ref if isinstance(ref,str) else fmt(ref,2)} {units}. {scope}. [Source]({link})")
    lines+=["","## Interpretation limits","",
        "A 3° descent contributes about 5.23% of aircraft weight forward. Compare required and idle along-path force and look at both speed and flight-path drift. "
        "Near-idle throttle is compatible with a nonzero N1 and nonzero thrust. "
        "The force reconciliation rows distinguish integrated load changes from the sum of observed force generators.",
        "",f"Airbus identifies gear as an important deceleration source and relates approach VLS to demonstrated stall speed; neither provides matched thrust maps. "
        f"[Airbus descent and approach reference]({AIRBUS}) · [OpenAP methodology]({OPENAP_PAPER})",
        "", "## Recommended investigation order", "",
        "1. Reconcile modeled A320 gear drag with variant-specific estimates and compare settled CFM56 idle with matched data if available.",
        "2. Validate A380 clean incidence, body pitch and lateral balance at matched mass and Mach. Compare wing/tail loads and wake before geometry or polar changes.",
        "3. Review the SR22 propeller's windmilling and governor omissions. Keep sustained elevator distinct from a trim actuator.",
        "4. Compare low-speed and cruise roll rates at the same delivered angle, and examine modeled inertia and lateral derivatives before tuning effectiveness or damping.",
        "",visual]
    (out/"CalibrationReport.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
    return lines

def package_results(directory):
    members={p.relative_to(directory).as_posix():p for p in directory.rglob("*") if p.is_file()}
    manifestfile=directory/"ArchiveManifest.json"
    manifestfile.write_text(json.dumps({n:p.stat().st_size for n,p in sorted(members.items())},indent=2)+"\n",encoding="utf-8")
    members[manifestfile.name]=manifestfile
    archive=directory.with_suffix(".zip")
    with ZipFile(archive,"x",compression=ZIP_DEFLATED,compresslevel=6) as zip_file:
        for name,path in sorted(members.items()):
            zip_file.write(path,name)
    with ZipFile(archive) as zip_file:
        if zip_file.testzip() or set(zip_file.namelist())!=set(members):
            raise ValueError(f"Archive verification failed: {archive}")
        for item in zip_file.infolist():
            if item.file_size!=members[item.filename].stat().st_size:
                raise ValueError(f"Archive member size mismatch: {item.filename}")
    print(f"Verified {len(members)} archive members at {archive}")

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    parser.add_argument("--build",default="RelWithDebInfo")
    parser.add_argument("--visual-file",type=Path)
    parser.add_argument("--repeat-reference",type=Path)
    parser.add_argument("--regression",default="See Regression.log")
    args=parser.parse_args()
    directory=args.directory.resolve()
    lines=report(directory,args.visual_file.read_text(encoding="utf-8").strip() if args.visual_file else VISUAL,args.build)
    if args.repeat_reference:
        root=args.repeat_reference.resolve()
        common=[p for p in root.rglob("*.csv") if p.name!="TestManifest.csv"]
        differing=[]
        for path in common:
            other=directory/path.relative_to(root)
            if not other.exists() or path.read_bytes()!=other.read_bytes():
                differing.append(path.relative_to(root).as_posix())
        message=f"Repeated batch CSV comparison: {len(common)-len(differing)}/{len(common)} files byte-identical."
        if differing:
            message+=" Differences: "+", ".join(differing)
        print(message)
        with (directory/"CalibrationReport.md").open("a",encoding="utf-8") as report_file:
            report_file.write("\n## Reproducibility\n\n"+message+"\n")
    git=lambda *argv:subprocess.check_output(["git",*argv],text=True).strip()
    print("\n".join(lines[:14]))
    (directory/"BatchInfo.txt").write_text(
        f"Git revision: {git('rev-parse','HEAD')}\nBuild: {args.build}\nPackage UTC: {datetime.now(timezone.utc).isoformat()}\n"
        f"Run directory created UTC: {datetime.fromtimestamp(directory.stat().st_ctime,timezone.utc).isoformat()}\n"
        f"SDK gitlink: {git('ls-tree','HEAD','sdk')}\nRegression: {args.regression}\n"
        "Working tree at packaging (diagnostic source and tooling edits only):\n"+git("status","--short")+"\n"
        "Outer dynamics step: 1/60 s, 20 Hz regular telemetry, 60 Hz roll telemetry. Existing hierarchical force-group substeps.\n"
        "Trim tolerance: 25 N parallel and normal, 100 N m pitch, no solving of side force, roll or yaw.\n"
        "Engine settle: 120 s at frozen pose. Simulator ISA-style atmosphere, zero wind and turbulence, no assistance. "
        "Existing density/sound speed use an uninterrupted lapse rate; pressure and turbofan temperature use a tropopause branch.\n"
        "CG and inertia remain model-fixed while setting test masses. Source for inputs: FlightCalibration.cpp validationCases.\n",
        encoding="utf-8")
    dictionary=Path(__file__).with_name("aerodynamic_validation_dictionary.md")
    (directory/"DataDictionary.md").write_text(dictionary.read_text(encoding="utf-8"),encoding="utf-8")
    package_results(directory)

if __name__=="__main__":
    main()
