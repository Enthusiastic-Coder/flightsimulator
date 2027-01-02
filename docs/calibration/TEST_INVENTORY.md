# Test inventory

## Stage 4G-C2 • 2027-01-02

FlightSimulator.SixAxisTrim checks the A320, A380 and SR22, profile restoration and resultant wrench. Total 60 permanent tests. --runtime-flow-test DIR --ui-only --geometry --orbit --heathrow --daylight adds scripted live orbit, readback and picking. See [equilibrium and laboratory guide](../physics/GEOMETRY_C2.md).

## Stage 4G-C • 2027-01-02

FlightSimulator.GeometryTrim tests three roots, positive wing offset and reset. Run --wind-tunnel-test for visual isolation. See [study](../physics/GEOMETRY_STUDY.md).


## Stage 4G-B • 2027-01-02

58 tests including FlightSimulator.RecoveryCoordination covering unwind, charging limits, sign-preserving trim transfer and transient inhibition. See the [withdrawal protocol](../systems/LONGITUDINAL_RECOVERY.md) for nonlinear screens.


## Stage 4G experimental review

FlightSimulator.LeafSensor runs --leaf-sensor-test with unequal branch durations, rotating frames, ballistic support, acquisition, filtering, release and invalid input. Total 57 permanent tests. See [regressions](REGRESSION_PROCEDURES.md).

## SDK-M1 review

SDK tests/validate.py and tests/MatrixInverse.cpp cover 4112 cases. Simulator ProfileK0 and MatrixPolicy distinguish the pinned legacy API from the SDK-M1 checked API.

## Stage 4F-K3 review

54 CTests. FlightSimulator.Compliance tests 24 oscillator cases against unilateral release time and energy. FlightSimulator.LoadPath checks 84 three-row combinations of travel, static and moving support, ordering, momentum and potential derivatives.

## 4F-K2 additions

52 permanent CTests. FlightSimulator.FixedSchedule covers credit, causality, catch-up and parsing. FlightSimulator.Presentation covers sign, cuts and scope lifetime. FlightSimulator.SpringClosure checks 24 midpoint damping and rate combinations. The managed schedule and parking matrices are separate experiments.

## 4F-K1 tests

49 permanent tests including six startup profiles and the default. See tests/ProductionPhysics.inl. NativeRecordingRoundTrip exercises v5–v8. Separate managed plans exercise 2,829 analytical profile cases, reversal, 12,207 matrix probes, common-state impact, full vehicle and live UI paths.

FlightSimulator.MechanicalTravel adds isolated spring, bottoming, coupled, normal-change, guard and release assertions. 42 CTests at [4F-J2](../physics/MECHANICAL_TRAVEL.md).

At the documentation snapshot with the Stage 4F-A addition, generated Ninja CTest definitions yielded these commands. Run via CTest to inherit configured environment and working directories. Runtime PATH values and absolute tool prefixes are deliberately omitted. Confirm registration in CMakeLists.txt. Re-enumerate after configuration changes.

|CTest|Program and arguments|
|---|---|
|FlightSimulator.AirbusFCU|`FlightSimulator.exe --autothrust-fcu-check unused`|
|FlightSimulator.TyreStudy|`FlightSimulator.exe --tyre-test`|
|FlightSimulator.WheelBalance|`WheelBalanceTests.exe`|
|FlightSimulator.CircularSurface|`FlightSimulator.exe --circular-test`|
|FlightSimulator.CoupledImpact|`FlightSimulator.exe --impact-test`|
|FlightSimulator.StructuralContact|`FlightSimulator.exe --structural-contact-test`|
|FlightSimulator.ForceMeasurement|`FlightSimulator.exe --force-measurement-test`|
|FlightSimulator.AirbusAutothrust|`FlightSimulator.exe --autothrust-test`|
|FlightSimulator.AirbusGuidance|`FlightSimulator.exe --guidance-test`|
|FlightSimulator.AirbusAutopilot|`FlightSimulator.exe --autopilot-test`|
|FlightSimulator.AirbusFlightControl|`FlightSimulatorAirbusFlightControlTest.exe`|
|FlightSimulator.HarrierProfileDrag|`FlightSimulator.exe --harrier-profile-drag-test`|
|FlightSimulator.HarrierConventionalAerodynamics|`FlightSimulator.exe --harrier-conventional-test`|
|FlightSimulator.HarrierLateralEquilibrium|`FlightSimulator.exe --harrier-lateral-test`|
|FlightSimulator.HarrierPropulsion|`FlightSimulator.exe --harrier-propulsion-test`|
|FlightSimulator.HarrierReactionControl|`FlightSimulator.exe --harrier-reaction-test`|
|FlightSimulator.HarrierAssistance|`FlightSimulator.exe --harrier-assistance-test`|
|FlightSimulator.HarrierHover|`FlightSimulator.exe --harrier-hover-test`|
|FlightSimulator.HarrierTransition|`FlightSimulator.exe --harrier-transition-test`|
|FlightSimulator.HarrierTransitionHandover|`FlightSimulator.exe --harrier-stage8b-handover-test`|
|FlightSimulator.HarrierGroundContact|`FlightSimulator.exe --harrier-stage9-ground-test`|
|FlightSimulator.HarrierWingGroundEffect|`FlightSimulator.exe --harrier-stage9-effect-test`|
|FlightSimulator.VirtualWindTunnel|`FlightSimulator.exe --wind-tunnel-test`|
|FlightSimulator.AtmosphericWind|`FlightSimulator.exe --atmosphere-test`|
|FlightSimulator.GroundPhysics|`FlightSimulator.exe --ground-physics-test`|
|FlightSimulator.MassProperties|`FlightSimulator.exe --mass-properties-test`|
|FlightSimulator.NativeRecordingRoundTrip|`FlightSimulatorNativeRecordingTest.exe`|

## Historical launch inventory

From 4F-C Regression/Plan.csv. This is an audit list of tags and command stems. It is not a runnable script. Check QtMain.cpp for the leading double dash, positional arguments and any preceding measurement or stop selector. Confirm test-specific definitions in FlightCalibration.cpp and tests. Avoid writing into historical tag directories.

|Tag|Mode|Command stem|
|---|---|---|
|Run|—|autothrust-robust|
|Contact|A|autothrust-contact|
|Before3B|—|autothrust-energy|
|Disabled|—|autothrust-matrix|
|C|—|autothrust-recovery|
|D|—|autothrust-handover|
|After/a320-lateral-calibration|—|a320-lateral-calibration|
|A|—|autothrust-protection-off|
|B|—|autothrust-protection-on|
|Stage2|—|autopilot-stage2|
|After/airbus-fbw-refinement|—|airbus-fbw-refinement|
|Contact|C|autothrust-contact|
|After/a380-lateral-calibration|—|a380-lateral-calibration|
|Original|—|autothrust-original|
|calibration-batch|—|calibration-batch|
|Stage1|—|autopilot-stage1|
|After/mass-properties-batch|—|mass-properties-batch|
|Contact|—|autothrust-contact|
|SR22|—|sr22-calibration|
|After/airbus-spoiler-calibration|—|airbus-spoiler-calibration|
|After/a380-aileron-calibration|—|a380-aileron-calibration|
|Clean|—|a380-clean-calibration|
|Contact|H|autothrust-contact|
|After/a380-gear-calibration|—|a380-gear-calibration|
|After/harrier-stage9|—|harrier-stage9|
|After/airbus-automatic-trim|—|airbus-automatic-trim|
|FCU|—|autothrust-fcu|
|HighLift|—|a380-highlift-calibration|
|Matcha|—|autothrust-match-a|
|After/harrier-stage9-effect-on|—|harrier-stage9-effect-on|
|Longb|—|autothrust-sustained-b|
|Longa|—|autothrust-sustained-a|
|Matchc|—|autothrust-match-c|
|After/harrier-stage7|—|harrier-stage7|
|After/airbus-trim-phases|—|airbus-trim-phases|
|a380-stage2-calibration|—|a380-stage2-calibration|
|Longd|—|autothrust-sustained-d|
|Longc|—|autothrust-sustained-c|
|Matchd|—|autothrust-match-d|
|After/airbus-flare-validation|—|airbus-flare-validation|
|PhasesD|—|autothrust-phases-d|
|After/atmosphere-validation|—|atmosphere-validation|
|Authority|—|autothrust-authority|
|After/ground-calibration|—|ground-calibration|
|After/harrier-stage8b|—|harrier-stage8b|
|After/harrier-stage6|—|harrier-stage6|
|After/airbus-alpha-sweep|—|airbus-alpha-sweep|
|Phases|—|autothrust-phases|
|PhasesC|—|autothrust-phases-c|
|After/a320-gear-calibration|—|a320-gear-calibration|
|H8|—|harrier-stage8|
|H3|—|harrier-stage3|
|After/harrier-stage2|—|harrier-stage2|
|After/sr22-equilibrium-followup|—|sr22-equilibrium-followup|
|After/harrier-stage9-effect-sweep|—|harrier-stage9-effect-sweep|
|H1|—|harrier-stage1|
|After/harrier-stage5|—|harrier-stage5|
|H4|—|harrier-stage4|
|After/airbus-spoiler-scheduling|—|airbus-spoiler-scheduling|
|After/wind-tunnel-test|—|wind-tunnel-test|
|Static|—|autothrust-effectiveness|

The permanent simulator includes the circular, tyre, structural and measurement checks, calibration dispatch, runtime flow and lifecycle fixtures. See [commands](../BUILD_AND_TEST.md). LabFC extra slopes, long runs and the additional 300 t fixture were supplemental harness builds. A tag in a CSV does not establish a permanent switch. Preserve the exact substitutions in 4F-C Methods/fcext.py and archived patches. Reconstruct only in isolated scratch copies with separate hashes. Do not substitute a lab binary for final regression.

## Available report utilities

Use the argument parser or inspect the script before running it. Some utilities expect historical folder structures or write to the working directory.

- tests/CircularReferences.py
- tests/CircularSummary.py
- tests/package_virtual_wind_tunnel.py
- tests/report_a320_gear_calibration.py
- tests/report_a320_lateral_calibration.py
- tests/report_a380_aileron_scheduling.py
- tests/report_a380_clean_calibration.py
- tests/report_a380_flare_response.py
- tests/report_a380_gear_calibration.py
- tests/report_a380_highlift_calibration.py
- tests/report_a380_lateral_calibration.py
- tests/report_a380_six_ailerons.py
- tests/report_a380_stage2_calibration.py
- tests/report_aerodynamic_validation.py
- tests/report_airbus_automatic_trim.py
- tests/report_airbus_autopilot.py
- tests/report_airbus_autothrust.py
- tests/report_airbus_energy.py
- tests/report_airbus_fbw_refinement.py
- tests/report_airbus_fcu.py
- tests/report_airbus_flare.py
- tests/report_airbus_flight_control.py
- tests/report_airbus_guidance.py
- tests/report_airbus_handover.py
- tests/report_airbus_protection.py
- tests/report_airbus_recovery.py
- tests/report_airbus_robustness.py
- tests/report_airbus_spoiler_calibration.py
- tests/report_airbus_spoiler_scheduling.py
- tests/report_airbus_trim_phases.py
- tests/report_aircraft_ground_physics.py
- tests/report_aircraft_mass_properties.py
- tests/report_atmosphere_validation.py
- tests/report_force_measurement.py
- tests/report_harrier_drag_stage1.py
- tests/report_harrier_stage2.py
- tests/report_harrier_stage3.py
- tests/report_harrier_stage4.py
- tests/report_harrier_stage5.py
- tests/report_harrier_stage6.py
- tests/report_harrier_stage7.py
- tests/report_harrier_stage8.py
- tests/report_harrier_stage8b.py
- tests/report_harrier_stage9.py
- tests/report_runtime_alpha.py
- tests/report_sr22_calibration.py
- tests/report_sr22_stage2.py
- tests/report_structural_contact.py
- tests/report_virtual_wind_tunnel.py

## Stage 4F-A • 2026-12-31

Run FlightSimulator.exe --impact-test for isolated checks and --impact-cost separately for timings. For each X in R K D P run FlightSimulator.exe --stop-X --autothrust-contact NEW_DIRECTORY with the literal single letter substituted. R observes the assigned response. Compare with historical A C H separately. Use a different destination per invocation. Methods in the 4F-A archive record the actual launch sequences and analysis. The scripts embed historical locations and must be reviewed before reuse.

## Stage 4F-D wheel results

FlightSimulator.exe --wheel-dynamics-test runs the permanent analytical fixture. Use --runtime-flow-test DEST --circle Audi --heathrow --circle-run --tyre-study --finite-wheel for C through G. Append --reverse-order for reversed policy order, or --finite-quick --reverse-wheels for contact permutations. DEST must be fresh. For historical controls remove --finite-wheel and test --level-coast separately. See the [build guide](../BUILD_AND_TEST.md).

## StaticSupport test and 4F-E runtime

FlightSimulator.StaticSupport invokes --static-support-test before GUI creation. It covers both signs, 30–480 Hz, braked and free spin, capture, lateral and combined support, deck translation, unloading, a simple tipping check and order permutations. The 29-test configuration retains the previous 28. The heavier GUI cases use --runtime-flow-test with --circle VEHICLE --heathrow --circle-run --static-study and a fresh output path. See OperatingGuide.md in the [4F-E handover](../SESSION_HANDOVER.md).

## Proving ground CTest • 4F-L

FlightSimulator.ProvingGround (--stunt-test) exercises default isolation, strip centres and seams, upward and downward overlapping layers, free reach, ideal speeds and unequal-height ballistics. Use the Methods scripts with the external evidence for full Audi launch sweeps, native video capture and deterministic comparisons.

## Storage infrastructure

Run python -B tests/test_calibration_storage.py twice (54 synthetic tests, disposable fixtures, Python 3.12). Run tests/CheckStorageScheduler.ps1 with -Simulator build/perf-relwithdebinfo/FlightSimulator.exe on the configured host to verify disabled state across commands and offline startup. Use a fresh synthetic job for physical transfer verification. See [operations](STORAGE_MANAGEMENT.md).

## 4F-D2 laboratory

31 total CTests including [brake study](../../tests/BrakeStudyTest.inl). Separate [carrier reference](../../tests/BrakeImpulseReference.py) and simulator experiments use managed storage. Raw video and benchmarks are separate runtime checks.

## Joint contact fixtures

Run the RelWithDebInfo CTests and archive --joint-matrix, --joint-reverse and --joint-cost independently. Run python -B tests/ContactReference.py with the full result directory for ballistic, contact, momentum and road checks. Generate Explorer.html once with tests/ContactExplorer.py against the same fresh layout. Both scripts need the full raw data.

## 4F-G • test 33

FlightSimulator.AntiLock invokes --abs-test on the simulator. Checks reverse signs, zero, state transitions, sample counts, reset and finite reaction, heat and grip across B6/B7 prescribed contacts with mirrored low grip and unloading. --abs-cost includes timing. --abs-dyno sweeps initial slip, load, angle, rate and command. Whole-vehicle and ordering comparisons require the managed plans separately.

## 4F-H automated coverage

35 CTest targets passed including direct rotational dynamics and library comparisons. Additional archived checks cover 1,867 plan keys, reversed ordering, time reversal and independent orientation references.

## H2 matrix and backend tests

38 CTests passed. MatrixPolicy adds seeded, singularity, scale, physical validation and limiter thresholds. RotationM1 and RotationM2 exercise the existing rotation suite through the corrected backends.


## Stage 4F-I update

40 CTests including SuspensionClock (six rates, frame patterns, pause, reset and midpoint conservation) and SuspensionBlock (finite brake coupling, contact order, 1 to 16 supports and lateral disturbances).

## Stage 4F-J review

41 permanent targets including FlightSimulator.PlatformImpulse (--platform-test). Nine dynamic pairs and 42 prescribed deck samples cover signs, angular momentum about a common origin, contact ordering, separation, work and grip. See --platform-cost for isolated timings.

### K3 Audi presentation addendum

TimingFixture.inl exercises positive and negative radian wrap and paired midpoint travel and steering. 54/54 on final K3.
