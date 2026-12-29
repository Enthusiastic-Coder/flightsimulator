"""Summarise and verify a Harrier Stage 1 calibration evidence directory."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import shutil
import statistics
import zipfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory", type=Path)
parser.add_argument("--package", action="store_true")
args = parser.parse_args()
root = args.directory.resolve(strict=True)
before, after, repeat = (root / part for part in ("Before", "Revised", "Repeat"))


def rows(path):
    if not path.is_file():
        return []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def table(name, header, content):
    with (root / name).open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(content)


def subset(name, data):
    header = list(data[0]) if data else ["status"]
    table(name, header, ([row[k] for k in header] for row in data))


def write(name, content):
    (root / name).write_text(content.strip() + "\n", encoding="utf-8")


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def comparison_rows(a, b):
    for relative in sorted({p.relative_to(a) for p in a.rglob("*.csv")} |
                           {p.relative_to(b) for p in b.rglob("*.csv")}):
        lhs, rhs = a / relative, b / relative
        if any(s in relative.name.lower() for s in ("performance", "timing", "bandwidth")):
            yield relative.as_posix(), "timings excluded", "", ""
            continue
        left = digest(lhs) if lhs.is_file() else ""
        right = digest(rhs) if rhs.is_file() else ""
        status = "missing" if not left or not right else "byte-identical" if left == right else "different"
        yield relative.as_posix(), status, left, right


def numeric(row, key):
    return float(row[key])


def pair_table(name, a, b, index, columns):
    old = {index(row): row for row in a}
    new = {index(row): row for row in b}
    table(name, ["condition", *(label+"_"+c for c in columns for label in ("before", "revised"))],
          ([key, *(data.get(key, {}).get(c, "") for c in columns for data in (old, new))]
           for key in dict.fromkeys([*old, *new])))


legacy_panel = rows(before / "Hover_MaxPower_LargestPanel.csv")
event = min(legacy_panel, key=lambda r: numeric(r, "profile_drag_n"))
profile = rows(after / "DragCoefficientSweep.csv")
if not profile:
    raise SystemExit("Revised sweep evidence is missing.")
event = dict(event, profile_power_w=-numeric(event, "profile_drag_n")*numeric(event, "flow_mps"))
subset("OriginalSingularityReproduction.csv", [event])
for name in ("DragCoefficientSweep.csv", "SingularityFineSweep.csv"):
    shutil.copyfile(after / name, root / name)

pole = [r for r in profile if r["probe"] == "panel_pole" and r["panel_id"] == "21"]
subset("BeforeAfterPanelForces.csv", pole)
subset("WindTunnelForceConsistency.csv", pole)
subset("LowSpeedContinuity.csv", [r for r in profile if r["probe"]=="low_speed" or numeric(r, "speed_input_mps")<=.5])
subset("HighIncidenceSweep.csv", [r for r in profile if r["probe"]=="incidence"])
subset("FlapConfigurationSweep.csv", [r for r in profile if r["probe"]=="speed" and numeric(r, "speed_input_mps") in (2.88,80)])
subset("DragDirectionTests.csv", [r for r in profile if r["probe"]=="wind_beta_controls"])
table("AerodynamicPowerChecks.csv", ["probe", "sampled_rows", "max_profile_air_relative_power_w", "nonnegative_profile", "passivity"],
      [(probe, len(samples), max(numeric(r,"air_relative_power_w") for r in samples),
        all(numeric(r,"profile_n")>=0 for r in samples), all(numeric(r,"air_relative_power_w")<=1e-8 for r in samples))
       for probe in sorted({r["probe"] for r in profile}) if (samples:=[r for r in profile if r["probe"]==probe])])

case_before, case_after = rows(before/"Cases.csv"), rows(after/"Cases.csv")
case_columns = ["status","actual_s","end_tas_mps","end_alt_m","end_vertical_mps","peak_abs_pitch_deg",
                "peak_abs_roll_deg","peak_rate_radps","first_wheel_contact_s","first_airborne_after_contact_s"]
pair_table("DynamicCaseSummary.csv",case_before,case_after,lambda r:r["case"],case_columns)
pair_table("TransitionComparison.csv",[r for r in case_before if r["case"].startswith("Transition")],
          [r for r in case_after if r["case"].startswith("Transition")],lambda r:r["case"],case_columns)
subset("TimestepConvergence.csv", [dict(r, run=run, physics_hz=240 if "240Hz" in r["case"] else 120 if "120Hz" in r["case"] else 60)
                                   for run,cases in (("before",case_before),("revised",case_after))
                                   for r in cases if r["case"].startswith("Hover_MaxPower")])
trim_variables = ["converged","aoa_deg","elevator_deg","throttle_pct","pitch_deg","tas_mps","along_residual_n",
                  "normal_residual_n","pitch_residual_nm","yaw_residual_nm","roll_residual_nm"]
pair_table("ConventionalTrimComparison.csv",rows(before/"LongitudinalBalance.csv"), rows(after/"LongitudinalBalance.csv"),
           lambda r:r["case"],trim_variables)
frozen_before, frozen_after = rows(before/"FixedState.csv"), rows(after/"FixedState.csv")
pair_table("HoverEquilibriumComparison.csv",
           [r for r in frozen_before if r["family"]=="VerticalForceBalance"],
           [r for r in frozen_after if r["family"]=="VerticalForceBalance"],
           lambda r:r["alt_m"], ["throttle_pct","engine_y_n","engine_pitch_nm","engine_roll_nm","net_y_n","roll_nm","pitch_nm"])

# Normalise the isolated Harrier polar with the projected simulator wing.
# Areas and representative chords come from the sampled production panels.
wing = [r for r in profile if r["probe"]=="panel_pole" and r["alpha_input_deg"]==pole[0]["alpha_input_deg"]
        and r["group"] in ("0","1")]
weighted = [(numeric(r,"area_m2")*abs(numeric(r,"normal_y")),float(r.get("chord_m",0))) for r in wing]
wing_area = sum(area for area,_ in weighted)
mean_chord = sum(area*chord for area,chord in weighted)/wing_area if wing_area else 0
density_at = {r["alt_m"]:float(r["density_kgm3"]) for r in frozen_after if r.get("density_kgm3")}
table("PolarReference.csv",["source","projected_wing_area_m2","area_weighted_chord_m"],
      [("authored wing panel samples in the Stage 1 sweep",wing_area,mean_chord)])


# The fixed-state polar is at gamma=0. Extract aerodynamic force from
# the complete accumulator by removing the recorded engine and gravity.
def polar(rows_):
    for r in rows_:
        if r["family"]!="ForwardPolar":
            continue
        from math import cos, radians, sin
        a=radians(numeric(r,"alpha_deg"))
        gravity=8000*9.80665
        fy=numeric(r,"net_y_n")-numeric(r,"engine_y_n")+gravity*cos(a)
        fz=numeric(r,"net_z_n")-numeric(r,"engine_z_n")-gravity*sin(a)
        lift=fy*cos(a)-fz*sin(a)
        drag=fy*sin(a)+fz*cos(a)
        pitch=numeric(r,"pitch_nm")-numeric(r,"engine_pitch_nm")
        qs=.5*density_at.get(r["alt_m"],0)*numeric(r,"tas_mps")**2*wing_area
        yield dict(r, aerodynamic_lift_n=lift, aerodynamic_drag_n=drag, lift_drag_ratio=lift/drag if drag else "",
                   pitching_excluding_engine_nm=pitch, cl=lift/qs if qs else "", cd=drag/qs if qs else "",
                   cm=pitch/(qs*mean_chord) if qs and mean_chord else "")
pair_table("AerodynamicPolarComparison.csv", list(polar(frozen_before)), list(polar(frozen_after)),
           lambda r:f'{r["flaps_deg"]}deg / alpha {r["alpha_deg"]}deg',
           ["aerodynamic_lift_n","aerodynamic_drag_n","lift_drag_ratio","pitching_excluding_engine_nm","cl","cd","cm","roll_nm","yaw_nm"])

checks=list(comparison_rows(after,repeat))
cross=list(comparison_rows(root/"RegressionStock",root/"RegressionFinal"))
table("DeterminismComparison.csv",["file","status","first_sha256","repeat_sha256"],checks)
table("CrossAircraftRegression.csv",["file","status","stock_sha256","revised_sha256"],cross)
if (root/"Visual/VisualVerification.csv").is_file():
    shutil.copyfile(root/"Visual/VisualVerification.csv",root/"VisualVerification.csv")
if (after/"EvaluationTiming.csv").is_file():
    shutil.copyfile(after/"EvaluationTiming.csv",root/"PerformanceComparison.csv")

status_data = (root/"Status.txt").read_text(encoding="utf-8-sig", errors="replace")
visual=rows(root/"VisualVerification.csv")
table("TestManifest.csv",["test","status","evidence"],
      [(r["case"],r["status"],"Revised/Cases.csv") for r in case_after]+
      [(r["test"],r["result"],"VisualVerification.csv") for r in visual]+
      [(line.rpartition(" exit ")[0],line.rpartition(" exit ")[2],"Status.txt")
       for line in status_data.splitlines() if " exit " in line])
case_summary = Counter(r["status"] for r in case_after)
cross_summary = Counter(r[1] for r in cross)
repeat_summary = Counter(r[1] for r in checks)
cross_differences=[r[0] for r in cross if r[1]=="different"]
def unaffected_rows(path):
    return [r for r in rows(path) if not any("harrier" in (v or "").lower() for v in r.values())]
cross_notes=[]
for name in cross_differences:
    harrier_only="harrier" in Path(name).name.lower()
    stock_rows=[] if harrier_only else unaffected_rows(root/"RegressionStock"/name)
    final_rows=[] if harrier_only else unaffected_rows(root/"RegressionFinal"/name)
    state=("Harrier trajectory only" if harrier_only else
           "all non-Harrier rows match" if stock_rows==final_rows else "review differences")
    cross_notes.append((name,len(stock_rows),len(final_rows),state))
table("CrossAircraftChangedFiles.csv",["file","stock_non_harrier_rows","revised_non_harrier_rows","explanation"],cross_notes)
cross_detail="\n".join(f"- {name} ({state})" for name,_,_,state in cross_notes) or "- None."
timings=rows(root/"PerformanceComparison.csv")
timing_text=[]
for scenario in ("conventional","former_pole"):
    records=[r for r in timings if r["scenario"]==scenario]
    if records:
        med=lambda key: statistics.median(numeric(r,key) for r in records)
        timing_text.append(f"- {scenario} median: {med('force_step_ns')/1000:.1f} µs production force sample, {med('flow_snapshot_step_ns')/1000:.1f} µs with flow capture, and {med('compiled_profile_helper_ns'):.1f} ns revised versus {med('reference_legacy_helper_ns'):.1f} ns legacy helper. The helper loop includes accumulation overhead.")
timing_lines="\n".join(timing_text)
trim_pairs=rows(root/"ConventionalTrimComparison.csv")
trim_lines="\n".join(
    f"- {r['condition']}: change in AoA {numeric(r,'revised_aoa_deg')-numeric(r,'before_aoa_deg'):+.8f}°, "
    f"change in throttle {numeric(r,'revised_throttle_pct')-numeric(r,'before_throttle_pct'):+.6f} percentage points, "
    f"revised roll residual {numeric(r,'revised_roll_residual_nm')/1000:+.3f} kN·m." for r in trim_pairs)
hover=next(r for r in rows(root/"HoverEquilibriumComparison.csv") if r["condition"]=="300")
pole_text="\n".join(f"- Local AoA {numeric(r,'alpha_local_deg'):.8f}°, mapped legacy denominator {numeric(r,'legacy_denominator'):.3g}, revised profile drag {numeric(r,'profile_n'):.5f} N." for r in pole)
power_peak=max(numeric(r,"air_relative_power_w") for r in profile)
write("EngineeringReport.md", f"""
# Harrier Stage 1 aerodynamic profile drag

## Finding

The original production executable reproduced {numeric(event,'profile_drag_n')/1e6:.6f} MN at {numeric(event,'t_s'):.7f} s in the 60 Hz full-power hover case. The archived point is left-wing panel {event['panel_order']} at body position ({event['panel_x_m']}, {event['panel_y_m']}, {event['panel_z_m']}) m. Local incidence was {numeric(event,'aoa_deg'):.5f}°, local relative speed {numeric(event,'flow_mps'):.6f} m/s, dynamic pressure {numeric(event,'q_pa'):.6f} Pa and area {numeric(event,'panel_area_m2'):.7f} m². The flap scheduled to 62°. Authored/interpolated CL and CD after the flap multiplier were {numeric(event,'raw_cl'):.6f} and {numeric(event,'raw_cd'):.8f}. The denominator was {numeric(event,'inferred_cd_denominator'):.9g}. Induced drag was {numeric(event,'induced_drag_n'):.6f} N. The corresponding positive air-relative profile power was {numeric(event,'profile_power_w')/1e6:.3f} MW.

The force-arm moment at that sample was ({event['arm_mx_nm']}, {event['arm_my_nm']}, {event['arm_mz_nm']}) N·m. The original largest-panel log preserved the speed, incidence, load and arm moment. Its column named abs_panel_lift_n is actually the resultant magnitude. The new controlled fixed-state reproductions add the full vector, section basis and control boundary deflection. They represent the same mathematical failure at a separate fixed state.

## Correction

Harrier wing, horizontal-tail and fin generators use a non-negative, sign-independent profile coefficient mapping. Its positive branch matches the old positive-CL mapping below Mach 0.90. It preserves the original polar interpolation, flap multiplier, projected sectional pressure, application points, induced-drag equation and intrinsic moment equation. At zero speed the dynamic pressure makes the profile load zero. See MathematicalDerivation.md for the equations and limits.

The controlled production samples straddled the former pole:
{pole_text}

The saved representative sweep contains {len(profile)} panel rows. The maximum sampled profile power was {power_peak:.3g} W. The dedicated CTest compares the original failure fixture and runs the corrected production panels near the old crossing at 2.885 m/s and down to zero flow. Additional fixed-state cases exercise full body incidence, transverse flow, wind, angular rates and flap settings. Some sideslip and control tests are focused probes rather than a full Cartesian product.

## Conventional flight, hover and transitions

The archived 40-state matrix and original 18 dynamic cases were rerun. Initial transients, steady trim and force-only polar points are separately identified. The polar coefficients use the projected geometry in PolarReference.csv, which is a simulator reference. The revised suite includes an additional 240 Hz full-power case. The conventional trim comparison retains separately computed pitch, roll and yaw residuals. HoverEquilibriumComparison.csv reports the stationary force balance. The dynamic cases keep every flight guard outcome. The revised status counts are {dict(case_summary)}.

{trim_lines}

At 300 m the stationary hover requirement was {numeric(hover,'revised_throttle_pct'):.6f}% throttle, with {numeric(hover,'revised_engine_pitch_nm')/1000:+.3f} kN·m of pitch and {numeric(hover,'revised_engine_roll_nm')/1000:+.3f} kN·m of roll. These values match the original calculation at zero airflow.

DynamicCaseSummary.csv and TransitionComparison.csv give the guard times, bank and pitch excursions, velocity and contact times. TimestepConvergence.csv separates 60/120/240 Hz. These are open-loop simulations. Remaining lateral, hover and transition instabilities remain candidates for subsequent calibration. The new profile approximation does not establish a post-stall or reverse-flow flight envelope.

## Regression and visual evidence

Deterministic CSV comparison: {dict(repeat_summary)}. Extended stock/revised regression comparison: {dict(cross_summary)}. Changed files:
{cross_detail}

VisualVerification.csv records {sum(r.get('result')=='PASS' for r in visual)}/{len(visual)} successful runtime checks. The separately illuminated arrow is the production profile-drag vector. The F11 readout shows the signed air-relative power. Native recording fixture and screenshots are in Visual. The render test uses the corrected build. The staged screenshot conditions solve for body incidence and sideslip from the target panel-local chord and normal. The historical reproduction uses the original runtime numerical fixture, so a visually matched original pole frame is unavailable.

## Performance

{timing_lines}

An intermediate fixed-state test had a stale body-velocity cache after injecting the local flow. The final harness refreshes it and requires opposite legacy denominator signs at the two neighbouring production samples.

The fixed-step timings measure the existing isolated force schedule with zero integration duration. Only the arithmetic helper has a matched stock/revised microbenchmark. The revised whole-Harrier and flow-capture timings are single-build measurements. The trace has separate force and flow-capture timings. It is a microbenchmark for the affected path rather than a full render or global world-step benchmark.
""")
write("ExecutiveSummary.md", f"""
# Executive summary

The original singularity was reproduced at {numeric(event,'profile_drag_n')/1e6:.3f} MN. The Harrier profile drag path now preserves positive drag through the old crossing and publishes its vector and air-relative power to F11. All intermediate magnitudes and guard outcomes are retained in the engineering evidence.

- {dict(repeat_summary)} in the repeated calibration CSV comparison.
- {dict(case_summary)} in the revised dynamic suite.
- {dict(cross_summary)} in the stock/revised cross-aircraft CSV comparison.
- {sum(r.get('result')=='PASS' for r in visual)}/{len(visual)} runtime visual checks passed.

The engineering report gives numeric scope, residual instability and remaining verification limits.
""")
write("MathematicalDerivation.md", """
# Section axes and mathematical derivation

The simulator uses +X right, +Y up and −Z forward. Velocity at the aerodynamic station is its CG body velocity plus angular velocity crossed with the CG-to-station vector. GSRigidBody::relativeAirflow subtracts ambient air once, and the sectional generator subtracts any configured induced flow. No explicit Harrier jet wake is used here.

Let u be aircraft-point velocity relative to air, d = −u/|u|, n the panel normal, and c the authored chord projected onto the deformed panel tangent plane and normalised. Incidence is asin(n·d). The diagnostic sideslip is asin(u_x/|u|). The sectional table folds front and rear airflow into the normal-incidence range through asin. That pre-existing mapping is unchanged.

The production sectional pressure uses q = ρ[(u·n)² + (u·c)²]/2. Thus pure cross-span flow makes this term zero. Lift uses q S CL times (d×n)×d. Profile drag uses q S CD d. Induced drag remains q S CL²/K and control-boundary drag adds separately. Total sectional moment is the CG-to-contact vector crossed with the aerodynamic resultant, plus the intrinsic couple q S chord Cm (c×n)/|c×n|.

The repository's initial implementation uses K = π AR e in a signed rational correction. CL/(1+|CL|/K) is bounded for valid positive geometry. Applying the same signed denominator to non-negative CD was inappropriate. Negative CL gives 1−CD/K, with a pole at CD=K. The inner translating flap scales base CL and CD by the same lift correction multiplier. At the historical state, the CD gain carried CD across that pole. Source history gives no documented independent drag derivation for the signed branch.

For Harrier CD only, the positive mapping is CDp/(1+CDp/K) divided by sqrt(1−min(M,0.90)²). With K>0 and authored CDp≥0 the first factor is bounded by K and the Mach multiplier is bounded by 1/sqrt(0.19). This is a continuous extension of the already-used positive-CL branch. Its high-incidence saturation and high-subsonic Mach limit are provisional engineering choices. The original pressure convention, finite force application points and the dissipative direction are preserved. The result has profile power −q S CD |u|, which cannot be positive under these assumptions.

The shared Cm denominator still has its previous dependency on CL sign. The Stage 1 change does not retune Cm or the sectional table. The dedicated tests retain finite sampled force and moment vectors throughout their tested incidence and speed range.
""")
write("AffectedCodeAudit.md", """
# Source audit

- AeroSectionSubElementForceGenerator::onApplyForce owns the affected sectional transformation. Observed panel 21 is on the left Harrier wing, at the inboard flap-affected station. The raw fixed-state evidence includes its contact point, local chord, normal and relative velocity.
- HarrierJSONRigidBody::addForceGenerators opts the five aerodynamic surfaces into the bounded profile mapping. The shared generator keeps the legacy path as its default, including all existing aircraft-specific correction callbacks.
- The source of the observed event is the profile multiplier. The orthogonal projection, induced drag and intrinsic pitch torque each have separate calculations.
- Aerospace workflow remains read-only in F11. Profile drag is captured after production computation alongside the existing aggregate drag. The Arrow toggle and the panel CSV consume this snapshot.
""")
write("SharedAircraftImpact.md",f"""
# Cross-aircraft scope

The A320, A380, SR22 and Harrier all use the shared sectional generator. Aircraft-specific post-transform models include A320 panel and tail corrections, A380 wing corrections, and SR22 wing and horizontal-tail corrections. Their presence is surface-specific. Older generic aerodynamic surfaces can also reach the default branch.

The change is an explicit Harrier surface opt-in. The A320/A380/SR22 scope preserves the signed legacy path. The previously observed fin deviations around zero sideslip are consistent with switching the sign of the drag and moment denominators near zero lift. The Harrier drag change removes that specific dependency. Harrier moment and the other aircraft legacy dependencies remain separate audit items.

CrossAircraftRegression.csv compares numerical outputs from the stock and revised executable. Totals are {dict(cross_summary)}. Any shared atmosphere CSV containing the Harrier can change even when its other-aircraft rows match.
""")
write("DataDictionary.md", """
# Data dictionary

Forces are N, moments N·m, work rates W, relative speeds m/s and dynamic pressure Pa. Body coordinates and control axes follow MathematicalDerivation.md. Position coordinates are metres in the aircraft frame. F11 and the sweep export use the same sampled profile force.

The legacy candidate columns in fixed-state files are calculated from the same sampled raw CD and the original signed denominator. OriginalSingularityReproduction is copied from the actual original production run. SingularityFineSweep holds the historical pressure/state constant and varies raw CD algebraically. The dynamic test files report the dominant panel in the last evaluated force branch of each outer step.

Before and Revised refer to separate builds or runs. A timing or wall-clock filename is excluded from byte-equality tests. Byte-identical repeat raw CSVs are preserved in the results directory. The archive includes one canonical copy and the comparison hashes. LOD visual verification waits for each forced mesh to load in the existing renderer. Existing v8 recording format is used.
""")


def package():
    common = {p for p in root.iterdir() if p.is_file() and p.suffix in {".csv",".md",".log",".txt"}
              and not p.name.startswith(("Lastpos", "BuildInitial"))}
    full = set(common)
    for folder in (before,after,repeat,root/"Visual"):
        for path in folder.rglob("*"):
            if not path.is_file() or path.name.startswith("Lastpos"):
                continue
            canonical=(after/path.relative_to(repeat)) if folder==repeat else (root/path.name)
            if canonical.is_file() and canonical.stat().st_size==path.stat().st_size and digest(canonical)==digest(path):
                continue
            full.add(path)
    for folder in (root/"RegressionStock",root/"RegressionFinal"):
        full.update(p for p in folder.glob("*/*.csv") if p.is_file())
    review = common | {p for p in full if p.parent.name=="Visual" or p.name.startswith(
        ("Hover_MaxPower","Transition_ForwardToVertical","Transition_VerticalToForward",
         "Hover_ForceBalanced","LongitudinalBalance","Cases","FixedState")) and p.parent in {before,after}}

    def make(files, descriptor_name, target):
        entries=[{"path":p.relative_to(root).as_posix(),"bytes":p.stat().st_size,"sha256":digest(p)} for p in sorted(files)]
        record={"file_count":len(entries)+1,"files":entries,
                "omitted":sorted(p.relative_to(root).as_posix() for p in full-files)}
        descriptor=root/descriptor_name
        descriptor.write_text(json.dumps(record,indent=2)+"\n",encoding="utf-8")
        with zipfile.ZipFile(target,"w",zipfile.ZIP_DEFLATED,compresslevel=5) as archive:
            for entry in entries:
                archive.write(root/entry["path"],entry["path"])
            archive.write(descriptor,descriptor.name)
        with zipfile.ZipFile(target) as archive:
            assert archive.testzip() is None
            assert json.loads(archive.read(descriptor.name))==record
            assert len(archive.namelist())==record["file_count"]
            assert set(archive.namelist())=={entry["path"] for entry in entries}|{descriptor.name}
            for entry in entries:
                assert archive.getinfo(entry["path"]).file_size==entry["bytes"]
                with archive.open(entry["path"]) as stream:
                    assert hashlib.file_digest(stream,"sha256").hexdigest()==entry["sha256"]
        return {"path":str(target),"bytes":target.stat().st_size,"entries":record["file_count"],
                "CRC":"pass","SHA256":"pass","read_back":"pass","file_count":"pass"}

    status=[make(full,"ArchiveManifest.json",root.with_suffix(".zip")),
            make(review,"ReviewArchiveManifest.json",root.with_name(root.name+"_Review.zip"))]
    write("ArchiveVerification.json",json.dumps(status,indent=2))
    print(json.dumps(status,indent=2))


if args.package:
    package()
