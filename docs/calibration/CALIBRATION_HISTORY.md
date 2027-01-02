# Calibration history

## Stage 4G-C2 • 2027-01-02

Verified 4G-C Review and executable hashes, replayed mesh and historical geometry, compared component loadings, balanced free response, two 163-case matrices and retrimmed withdrawal. Use the job Commands.txt for exact executable and environment per run. See [equilibrium and laboratory guide](../physics/GEOMETRY_C2.md).

## Stage 4G-C • 2027-01-02

Five integration rates, 720 polar probes, 144 derivative probes, 594 validation requests. Retain the initial test errors separately. See AircraftAerodynamicGeometryStage4GC_20270102_112146_986. See [study](../physics/GEOMETRY_STUDY.md).


## Stage 4G-B • 2027-01-02

[4G-B](../systems/LONGITUDINAL_RECOVERY.md) compared full deterministic prefixes, controller ablations, matched moment scans and 600 s extensions. Historical F4 at 102.667 s and experimental G8 at 150.167 s both terminated on the A320. Retain failures as baselines.


## Stage 4G experimental review

[4G](../physics/FORCE_MEASUREMENT.md) · AirbusPhysicalFeedbackStage4G_20270102_085243_256. Baseline 56/56 and revised 57/57. Same-binary F0 and F4 repeats each matched 87 numerical files. Keep rejected withdrawals and the earlier gear-drag misclassification for diagnosis.

## 4F-K3A experimental review

D:\FlightSimulator\calibration-results\MechanicalContactCorrectionStage4FK3A_20270101_233107_577 • Windows RelWithDebInfo 14c3a7b68134491e02f31fef5211645a1f18911402e81c4e51304fb43738ce16. 56/56. Matched post-SDK-M1 production and experimental baselines. See Results/Branches.csv and Results/Rig.csv. No default migration.

## SDK-M1 review

Initial ProfileK0 and MatrixPolicy failures expected the historical defect. Final 54/54, 12207 unchanged H2 rows and 75 rotation comparisons with changes confined to inverseDelta and customResidual. See SDKMatrixInverseM1_20270101_230620_170.

## Stage 4F-K3 review

K3 job `D:\FlightSimulator\calibration-results\MechanicalContactIntegrationStage4FK3_20270101_215341_000`, SHA-256 `0ae25d672adc0fcdf3e22b4f40733706147888ff6030bf8c3eb262ce97ac3680` for the simulator. See ComparisonAudit.csv for exact and nonmatching files, TestManifest.csv for guards and ContactLedger.csv for unmet gates.

## Stage 4F-K2 • Comprehensive • 2027-01-01

[Timing study](../physics/SUSPENSION_TIMING.md) at `D:\FlightSimulator\calibration-results\FixedTimestepSuspensionStage4FK2_20270101_204827_317`. 49 baseline and 52 revised CTests passed. Six rates, multirate comparison, matched repeats, inclined holds and unmodified historical suites. See EngineeringReport.md and receipt beside the results. Production unchanged.

## 4F-K1 • ProductionPhysicsStage4FK1_20270101_191215_436

Comprehensive Windows RelWithDebInfo verification, 49 tests. Checked M2/R0/T0 startup and K0 restart. All 2,829 analytical comparisons repeat and reverse exactly. Of 1,834 archive rows, 1,809 exact, 18 timing, one geometry permutation, six quantified changes in fitted SR22 and Harrier support. No outcome changes across 1,985 paired results including guard, limited and skipped rows. Retain the 26 Airbus control terminations and two Harrier clearance guards. Pinned isolated leaf cost rose from about 201 to 312 ns. Matched vehicle medians varied less than 5% on that processor, with noisy unrestricted runs and long tails. See [handover](../SESSION_HANDOVER.md) and the indexed EngineeringReport. No promotion of R3 or experimental contact.

## 4F-J2 • MechanicalSuspensionStage4FJ2_20270101_182945_774

[Bottoming study](../physics/MECHANICAL_TRAVEL.md) reproduced J controls and tested sequential and coupled stops. Preserve negative results including A320 amplification and the severe 500 t case.

Chronological evidence register at the handover revision. Each heading is the exact extracted directory under `build/calibration-results` from the repository root. ZIP names are relative to that same root. See [index](ARCHIVE_INDEX.csv) for paths, receipts, variants and dependencies. A report may survive only in a Review or working directory. Missing means absent from this inventory. A source stem points to today's implementation family. See the [map](../SOURCE_CODE_MAP.md).

The indented observations are selected historical passages from local project reports, including superseded diagnoses and failures. Read them at the stated stage date. They are not fresh runs or proof that every trial was adopted. [Accepted baselines](ACCEPTED_BASELINES.md) and [rejections](REJECTED_CANDIDATES.md) govern interpretation. Executable hashes are only assigned where identified. Consult the original manifest for intermediate binaries.

## AerodynamicCalibration_20261227_141215_278

**Initial aircraft trim and polar audit / FlightCalibration**

> Headless calibration, RelWithDebInfo. Numbers in this report are simulator measurements or labeled estimates.

> Paired extended-minus-retracted attributed gear drag across candidates: 0.70–1.24 kN.

> Full-command roll cases reached their hydraulic target in 0.32–0.32 s where measurable. Peak measured roll-rate magnitude was 4.02–26.52 deg/s. The telemetry records left/right target and actual values, wing load changes, rates, roll moments and coupled yaw. Bank-limited runs stop at 65°.

> Gear drag is a small attributable term in these runs. Compare it with variant-specific data before changing it. No matched idle map for the exact CFM56 variant and conditions was obtained, so these tests do not establish excessive idle thrust. Compare flap settings at the same speed, mass and gear state, using the separate profile and induced terms.

- Local reports CalibrationReport.md
- Executable evidence unresolved in summary evidence
- Full AerodynamicCalibration_20261227_141215_278.zip
- Review missing

## A320GearDragCalibration_20261227_150324_115

**A320 configuration drag / BA320RigidBody**

> The wheel force previously added 0.05 rho V² per leg, equivalent to q times 0.1 m². The three A320 legs therefore contributed 0.30 m² of effective drag area, or 0.00245098 on the existing 122.4 m² reporting reference. The calculation already used local TAS, local density and the existing suspension attachment positions. The old model gave no per-aircraft allowance for exposed wheels, struts and gear assembly interference. It also gated the aerodynamic term on the fully-down contact lock.

> The same wheel force generator now uses q at the individual gear point and the A320-specific share of S ΔCD. The radius-squared weights provide approximately 25% nose and 37.5% per main gear. The assigned forces oppose local body-frame air velocity, including the contribution from body rates and the existing wind path. The original force application computation supplies each moment about the CG. The measured aggregate replaces the generic term. Clean and high-lift polars carry no explicit gear increment. Ground-contact enablement, braking, suspension and the seven-second actuator retain their existing logic.

> All 406 fixed-state samples passed, including zero flow. The force and moment deltas matched the logged gear wrench. The small CG-relative yaw is explained by the model's lateral CG offset; the plane-centred yaw and roll reconcile. The measured total drag tracks q and gear exposure in both directions, with no residual at the retracted lock.

- Local reports CalibrationReport.md
- Executable evidence unresolved in summary evidence
- Full A320GearDragCalibration_20261227_150324_115.zip
- Review missing

## A380CleanWingCalibration_20261227_153937_607

**Clean swept wing audit / A380CleanAerodynamics**

> The legacy solver transformed all three section coefficients using a lift-dependent denominator and the same unswept Prandtl–Glauert multiplier. Mach 0.85 therefore amplified even stalled lift by about 1.90. The A380.afl source is an Airfoil Maker sectional table with attached slope 0.113/degree, section zero lift −2.48° and positive peak 1.65. There is no validated provenance for treating it as a whole-aircraft polar.

> The precise table loader also restores the fin's authored zero-Cm plateau. The shared legacy loader interpolates across equal runs and injects yaw at neutral flow. The physical fin moment axis and tail geometry are retained.

> 114 numerical CSVs were byte-identical in two runs, with zero numerical deltas and identical classifications. - Original A380 references reproduced archived drag within 0 N. - Six A320 and SR22 cases matched the archives, including the newer A320 gear result. Maximum drag delta 0 N. The Harrier uses the unchanged default evaluation path. - 62420 paired telemetry timestamps. Skipped and failed cases remain in the manifest. - The approximation lacks validated clean tail downwash, aeroelastic twist, transonic shock or buffet modelling and wave drag. The next high-lift calibration should check the device polar against the revised baseline, tail flow and available approach thrust.

- Local reports CalibrationReport.md
- Executable evidence unresolved in summary evidence
- Full A380CleanWingCalibration_20261227_153937_607.zip
- Review missing

## A380CleanAerodynamicsStage2_20261227_161624_886

**Separate clean drag residual and trim / A380CleanAerodynamics**

> Stage 1 reproduction matched 118 archived CSVs byte-for-byte on revision 8c30543 before the source changes. The final RelWithDebInfo runs matched 67 deterministic CSVs, including classification and telemetry. Maximum numerical difference was zero. Wall-clock performance timings are excluded from deterministic comparison.

> Left wing: surface 440.722 m², horizontal projection 433.465 m², weighted normal incidence 4.341°. - Right wing: surface 442.342 m², horizontal projection 435.164 m², weighted normal incidence 4.334°. - Left tail: surface 68.695 m², horizontal projection 68.085 m², weighted normal incidence 4.667°. - Right tail: surface 68.781 m², horizontal projection 68.170 m², weighted normal incidence 4.667°.

> The .body quadrilateral endpoints define a chord surface independent of the exterior mesh. The leading-to-trailing chord is resolved from paired edges. The solver projects the forward chord into the local normal plane before computing chordwise dynamic pressure and the intrinsic moment axis. AoA derives from normal projection against local air-relative flow. The measured chord and normal incidences need not agree exactly on twisted or dihedral panels. The source inspection found no duplicate incidence or camber correction. The original geometry and 845 m² coefficient reference are retained. The authored centreline roots and their covered area are included in the lifting-surface approximation. No separate interference map is available.

- Local reports CalibrationReport.md
- Executable evidence unresolved in summary evidence
- Full A380CleanAerodynamicsStage2_20261227_161624_886.zip
- Review missing

## A380HighLiftCalibration_20261227_164324_975

**High lift first evidence / A380HighLiftAerodynamics**

> The Stage 2 model integrated mirrored mesh-derived coverage and actual actuator angles, but applied device lift through the legacy finite-wing/Prandtl–Glauert coefficient path. Profile drag and intrinsic Cm device increments inherited the same Mach factor. Clean and high-lift wake used different downstream attenuation. The revised model retains the Stage 2 clean reference, actuator logic and existing panel geometry. The PFD continues to use its separate pre-calibration surrogate.

> The retained flap/slat angles are 0/0, 0/20, 8/20, 17/20, 26/23 and 33/23 degrees. Flap and slat rates remain 3 and 2.5 degrees per second. The staging CSV isolates flap lift, slat lift and stall, profile drag, intrinsic moment and wake. Stage B audits geometry and retains the Stage 2 model. The segment-specific chord ratios first act in Stage C. The final two stages use the same production equations. The same airborne lever detent cannot directly command CONF 1 to 1+F; the manifest retains that unsupported transition. The other nine paths use production actuator rates, including automatic retraction.

> The paired logs contain 33944 matched or one-sided timestamps. Configuration changes hold the original settled throttle, elevator and stabiliser, and run the real actuator and six-DOF integrator. Idle tests hold trim and ramp down through the existing spool model. Specific energy and IAS are separate signals; airspeed can rise as the path steepens while mechanical energy falls.

- Local reports CalibrationReport.md
- Executable evidence unresolved in summary evidence
- Full A380HighLiftCalibration_20261227_164324_975.zip
- Review missing

## A380HighLiftCalibration_20261227_164722_274

**High lift follow-up / A380HighLiftAerodynamics**

> The Stage 2 model integrated mirrored mesh-derived coverage and actual actuator angles, but applied device lift through the legacy finite-wing/Prandtl–Glauert coefficient path. Profile drag and intrinsic Cm device increments inherited the same Mach factor. Clean and high-lift wake used different downstream attenuation. The revised model retains the Stage 2 clean reference, actuator logic and existing panel geometry. The PFD continues to use its separate pre-calibration surrogate.

> The retained flap/slat angles are 0/0, 0/20, 8/20, 17/20, 26/23 and 33/23 degrees. Flap and slat rates remain 3 and 2.5 degrees per second. The staging CSV isolates flap lift, slat lift and stall, profile drag, intrinsic moment and wake. Stage B audits geometry and retains the Stage 2 model. The segment-specific chord ratios first act in Stage C. The final two stages use the same production equations. The same airborne lever detent cannot directly command CONF 1 to 1+F; the manifest retains that unsupported transition. The other nine paths use production actuator rates, including automatic retraction.

> The paired logs contain 34246 matched or one-sided timestamps. Configuration changes hold the original settled throttle, elevator and stabiliser, and run the real actuator and six-DOF integrator. Idle tests hold trim and ramp down through the existing spool model. Specific energy and IAS are separate signals; airspeed can rise as the path steepens while mechanical energy falls.

- Local reports CalibrationReport.md
- Executable evidence unresolved in summary evidence
- Full A380HighLiftCalibration_20261227_164722_274.zip
- Review missing

## A380GearDragCalibration_20261227_172059_017

**Gear increment / A380GearAerodynamics**

> Airbus gives nominal nose tyre dimensions of 1.270 × 0.455 m and main tyre dimensions of 1.400 × 0.530 m. The imported visual model contains one nose axle, two per wing bogie, and three per body bogie, with two tyres per axle. The measured visual wing bogie axle spacing is 1.564 m and the body bogie axle train spans 3.218 m. The suspension model uses one physical channel per gear with radii 0.60/0.62 m; those remain the ground model parameters.

> The approach matrix changed from {'Converged': 94, 'Throttle limited': 2} to {'Converged': 95, 'Throttle limited': 1}. All 48 gear-retracted cases matched.

- Local reports CalibrationReport.md
- Executable evidence unresolved in summary evidence
- Full A380GearDragCalibration_20261227_172059_017.zip
- Review missing

## A380LateralStabilityCalibration_20261227_194018_973

**Symmetry and directional response / BA380RigidBody**

> The A380 now uses ten outer integration strips on both wings. Authored vertices, attachment points, control boundaries, gear, inertia, CG and aerodynamic coefficients are unchanged. The accepted gear-drag build was reproduced first. 115 numerical CSVs matched the accepted local archive byte for byte.

> Positive moments use conventional right-wing-down and nose-right signs. The existing 6.58 mm leftward CG and nonzero inertia products were retained. The centred-CG counterfactual quantifies its contribution. Frozen reflections isolate wing attribution. The common 5, 8, 10 and 15 grids independently recompute local forces and wake. Common 10 preserves the original left resolution and improves symmetry without the panel count and larger longitudinal changes of common 15. A second A380-only correction retains each clipped aileron panel's own neutral normal during actuation. AileronNeutralReturn.csv shows the force and normal change after a 12.5° deflection and return to zero. The common-count diagnostic geometry variants retain the legacy normal reset, so the production run separates the two fixes.

- Local reports EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full A380LateralStabilityCalibration_20261227_194018_973.zip
- Review missing

## A320LateralStabilityCalibration_20261227_200736_874

**Lateral trim and derivatives / BA320RigidBody**

> Clipped A320 aileron and manual spoiler panels had the same neutral restoration defect found on the A380. The independent aileron, spoiler and rudder hinges also received a second full rotation after their panel's weighted hinge rotation. The A320 now restores each panel's original normal and applies the local hinge once. Elevator, stabiliser and flap/slat return probes found no restoration error. The elevator retains stabiliser incidence.

> Both wings have 25 authored strips and 34 generated leaves. The authored planform quads mirror, while the generated surface areas are approximately 57.846 m² left and 57.901 m² right. Frozen left-to-right and right-to-left loads isolate the odd wing component. An actual common-strip rebuild was unwarranted because the authored grids already match. Preserving the existing integration also retains the longitudinal baseline and the panel recorder layout.

- Local reports EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full A320LateralStabilityCalibration_20261227_200736_874.zip
- Review A320LateralStabilityCalibration_20261227_200736_874_Review.zip

## AirbusSpoilerCalibration_20261227_215532_907

**Section spoiler response / AirbusSpoilerAerodynamics**

> The A320 has two authored spoiler groups per wing. Its previous model rotated a weighted part of the wing normal and included generic hinge drag. The A380 has four independent mesh parts per side in all six LODs. It previously had no active spoiler actuator or aerodynamic spoiler boundary. The new A380 binding uses the existing LOD 0 panel span and projected area, mirrored about the measured mesh centre. A320 visual assets have no independent spoiler parts. The four existing A320 actuator channels are retained. A380 spoilers animate live and stay at neutral during replay because v6 has no spoiler channels.

> Candidate tests vary both gains by ±20%, shorten the affected chord by 0.12 and raise the angular exponent by 0.45. The provisionally selected values represent the centre engineering model and do not target a chosen roll rate. The separate physical plate footprint limits the profile drag, while the larger affected wing footprint bounds the lift loss. Same-wing span fractions partition neighbouring groups so their areas are counted once. The AoA dependence enters through the existing clean, high-lift and aileron polar. Local Mach enters through that same polar and the actual dynamic pressure.

> The final calibrated sectional polar includes a bounded local lift loss on the covered part of the wing. This loss acts on positive baseline sectional lift in proportion to span overlap, estimated affected chord and a power of sin(deployment). At nonpositive sectional lift the lift-loss term is zero. Drag uses local sectional dynamic pressure times the exposed plate’s area ratio, with sin²(deployment) and an order-one pressure factor. The two sine factors approximate exposed front area and projected flow reaction. Generic NASA and DATCOM references support the structure and geometry dependencies. The gains are provisional engineering estimates. No public matched A320/A380 sectional dataset was found to determine the gains or separated-flow onset.

- Local reports EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusSpoilerCalibration_20261227_215532_907.zip
- Review AirbusSpoilerCalibration_20261227_215532_907_Review.zip

## AirbusSpoilerScheduling_20261227_231520_205

**Automatic allocation / AirbusSpoilerController**

> The shared allocator takes normalized roll demand, a manual speedbrake request, ground arming, and sensed flight conditions. It issues per-group targets in the configured actuator range. The existing hydraulic system moves the surfaces at the calibrated rates, then the unchanged spoiler aerodynamics consume actual deflection.

> Automatic dump needs arming, near-idle thrust and both main gear sides in resolved contact. A320 uses its two main legs. A380 uses both wing gear legs. Airborne qualification takes 0.6 s. The idle gate is 3% lever, and the simulator reject gate uses a prior 70% lever command and a horizontal ground-speed proxy. Loss of contact cancels full dump immediately and preserves eligibility for a 0.6 s bounce window. Actual surfaces retract at their normal rate. Thrust advance cancels the dump and the bounce. Landing qualification clears below 35 kt on both main gear sides and when touchdown occurs with arming or automation off. The model omits one-leg partial lift dump, reverse-thrust logic, hydraulic failure logic, auto-brake coupling and any flight-envelope protections.

> Interlocks passed 62 cases. Dynamics statuses were {'Completed': 38}. Archived regression table comparisons were {'Byte identical': 34}. Repeated numerical output comparison was {'Byte identical': 645}. Timing samples are excluded.

- Local reports EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusSpoilerScheduling_20261227_231520_205.zip
- Review AirbusSpoilerScheduling_20261227_231520_205_Review.zip

## SR22AerodynamicPropellerCalibration_20261227_233715_644

**Propeller and airframe separation / SR22Propeller**

> The simulator represents a normally aspirated IO-550-N SR22 with the prepared 78-inch three-blade propeller, 144.9 ft² reference wing and 11.67 m span. It keeps the authored 0/16/32° flap detents and historical 3,600 lb simulation reference. The sources cover different serial ranges. The earlier 32° geometry and the project mass should be treated as a mixed simulator baseline rather than an identified aircraft serial. The adjacent 13772-004 performance tables provide useful comparison data at comparable masses. The prepared model has no fuel or payload mass-distribution system.

> CorrectionStageComparison.csv progresses from hinge corrections (0), to clean wing and elevator flow (1), localized flaps and parasite drag (2), the coupled power, propeller and governor model (3), and wake (4–5). The final stage compares neutral-pilot manual trim with held elevator. Original values are in Before. The unsuccessful first candidate is retained separately in InitialCandidateStageComparison.csv.

- Local reports EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full SR22AerodynamicPropellerCalibration_20261227_233715_644.zip
- Review SR22AerodynamicPropellerCalibration_20261227_233715_644_Review.zip

## SR22Stage2Calibration_20261228_093247_996

**Power and trim response / SR22RigidBody**

> Cruise convergence improved from 10/18 to 18/18. The 1,400 kg / 3,000 ft / 160 kt TAS case changed from -10.5° at a failed bound to 1.231°. - Historical trim cases 4/4. Neutral-pilot approach trim 24/27. The remaining cases have separate strict pilot-authority probes. - Verified full-equilibrium launches 6/6. The diagnostic reports applied offsets and launch-wrench agreement. The aircraft remains manually controlled. - Repeat comparison {'Byte identical': 269, 'Identical reordered': 1}. Cross-aircraft comparison {'Byte identical': 548, 'Static scope check only': 1}. Wall-clock timings are excluded.

> The archived A320 v5 fixture was supplied to a separate isolated probe. Its successful seek and world-position result matched the original byte for byte. The fixture and comparison CSV are included.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full SR22Stage2Calibration_20261228_093247_996.zip
- Review SR22Stage2Calibration_20261228_093247_996_Review.zip

## AircraftMassCGInertiaCalibration_20261228_100345_987

**Loading and reference origins / AircraftMassProperties**

> The three active mass-property tensors are realizable and retained. The Airbus tensors have a legacy mesh-derived 3× multiplier; the SR22 tensor is explicitly authored. Component estimates are available in F11 and isolated tests. - The shared off-centre force application uses a lever in the same frame as the force. Tested maximum CG-shift moment error 5.45644e-08 N·m. - Determinism {'Byte identical': 424}. Pre/post production comparison {'Byte identical': 924, 'Identical reordered': 1}. Build, mass tests and native recording checks passed. - Isolated estimates do not validate certified load envelopes or inertia. Production aircraft retain mass-only calibration changes and the reviewed contact/recording behaviour.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AircraftMassCGInertiaCalibration_20261228_100345_987.zip
- Review AircraftMassCGInertiaCalibration_20261228_100345_987_Review.zip

## AircraftGroundPhysicsCalibration_20261228_104212_064

**Support and ground handling / AircraftWheelContact**

> Ground case dispositions {'LegacyGround': {'Completed': 96, 'Flight guard': 2, 'Liftoff not sustained': 2}, 'Revised': {'Completed': 97, 'Flight guard': 2, 'Liftoff not sustained': 1}, 'Repeat': {'Completed': 97, 'Flight guard': 2, 'Liftoff not sustained': 1}}. Deterministic repeat {'Byte identical': 102}. Archived aircraft comparisons {'Byte identical': 578, 'Numerical roundoff': 329, 'Missing': 1, 'Different': 16, 'Equivalent reordered': 1}.

> The normal reaction is computed as max(0, kx + progressive bump term + c × compression rate × contact engagement), with the design-load bound applied afterward. The longitudinal slip ratio is (radius × wheel angular speed − ground speed) divided by max(2 m/s, absolute tread speed, absolute ground speed). Longitudinal and lateral forces share the limit μ × resolved normal load. Tyre reaction torque is opposite the contact force times radius. Brake torque is bounded by the torque needed to stop the wheel during one internal step.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AircraftGroundPhysicsCalibration_20261228_104212_064.zip
- Review AircraftGroundPhysicsCalibration_20261228_104212_064_Review.zip

## A380ParkingTakeoffFix_20261228_140350_014

**Heavy parking and takeoff / BA380RigidBody**

The A380 preload uses the actual unloaded gear heights in the force-balance equations.
The solver accepts stationary bump-stop support while a station has positive stiffness
under the existing load cap. It passes effective contact points to the aircraft parking
terrain fit. Mechanical strut travel and the runtime ground-contact law retain their
existing limits.

## 500-tonne results

| Metric | Previous | Revised |
|---|---:|---:|
| Parked peak summed normal reaction | 8.226 MN | 5.134 MN |
| Last sampled parked normal reaction | 4.903 MN | 4.903 MN |
| Takeoff time limit | 45 s | 65 s |
| Takeoff outcome | Liftoff not sustained | Completed |
| First sampled zero wheel load | Outside window | 45.52 s at 2,167 m |
| Final reported altitude | 0.43 m | 39.47 m |

The 60 Hz integrator and 20 Hz telemetry reruns matched across 102 numerical
CSVs. 65 of 65 standalone A320 and SR22 telemetry files matched
the previous accepted batch. The ground-physics CTest includes a 500-tonne static
force and moment balance check using the actual A380 contact stations. Timing CSVs
are excluded from byte comparisons.

Flat plane only. Three CTests passed. No paired ZIP found.

- Local reports Verification.md
- Executable evidence unresolved in summary evidence
- Full missing
- Review missing

## AirbusFlyByWireCalibration_20261228_143524_720

**Direct versus assisted controls / AirbusFlightControl**

> Airbus A320 and A380 opt-in flight control with Direct retained as default. The batch covered 822 airborne cases and 12 ground cases. Guard terminations and test limits appear in the engineering report and raw telemetry.

> Four historical reference setups per aircraft were used for paired 6-DOF tests. Undisturbed runs use 180 seconds in cruise and 60 seconds on approach. Standard cases run at 60 Hz and record at 20 Hz. Both laws start with the same force-balanced condition, and test axes use a positive-nose-up, positive-right roll and yaw convention. The airspeed proxy and automatic test guards are inherited from calibration.

> Ground testing recorded 11 completed runs and 1 guard termination. All 12 native recordings passed save and reader checks. The ground suite uses the accepted gear and ground models. Takeoff input profiles are the same as the deterministic ground regression. Go-around and rejected takeoff exercise the normal spool and contact paths. The 500-tonne A380 first unloaded after 45.42 s and sustained liftoff, reaching 27.0 m at the end of the test. The A320 go-around exceeded the ground harness altitude ceiling of 160 m with a final sampled altitude of 160.5 m.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusFlyByWireCalibration_20261228_143524_720.zip
- Review AirbusFlyByWireCalibration_20261228_143524_720_Review.zip

## AirbusFBWStage1Refinement_20261228_155909_721

**Normal Law comparison / AirbusFlightControl**

> Direct stays default. Refined Normal control separates pilot demand from protection-limited demand. The matched expanded run recorded 693 completed, 16 terminated. Refined repeat comparison recorded 713 byte identical, 1 excluded wall clock or metadata. The low-speed control stop, alpha priority, and recovery limits are documented with matched trajectories.

> The expanded refined run included 36 cases with an alpha limiting flag and 45 cases that sampled the physical aileron stop. Both signed full mouse travel commands produced 15.00 deg/s pilot request in the default profile. Raw-to-processed mapping uses the same curve as Qt, including independent pitch sensitivity, dead zone and expo. Relative Mouse saturates accumulated counts at full travel, and Virtual Joystick clamps displacement against the same indicator bounds. No second curve was added. Physical joystick hardware and input capture were distinct from the deterministic mapping tests.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusFBWStage1Refinement_20261228_155909_721.zip
- Review AirbusFBWStage1Refinement_20261228_155909_721_Review.zip

## AirbusRuntimeAlphaProtectionFix_20261228_163823_659

**Runtime eligibility and lifetime fixes / JSONRigidBodyCollection**

> Two independently reproduced faults were traced to live mesh ownership and destruction of never-created Qt GPU timer-query wrappers. Both causes were corrected. Final placement tests verified all four aircraft at Heathrow and Gibraltar, with both F7 and the toolbar, plus stale-request rejection. Repeated A380/F11 shutdown tests and the pending-reset close passed.

> Both Airbus alpha schedules now use sampled body AoA from the existing aerodynamic force solver. The old A320 clean cruise 10°/12° thresholds exceeded the sampled 8.5° lift peak. The recalibrated 6.60°/7.44° thresholds are provisional simulator limits. Similar configuration-specific corrections apply to the A380. The model and engine coefficients did not change.

> 709 of 725 revised dynamic traces completed. Sixteen hit the existing clearance guard. The repeat matched 730 numerical files byte for byte. The full and review archives contain the evidence and known validation limits.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusRuntimeAlphaProtectionFix_20261228_163823_659.zip
- Review AirbusRuntimeAlphaProtectionFix_20261228_163823_659_Review.zip

## AirbusAutomaticPitchTrim_20261228_185430_250

**Trim ownership / AirbusAutomaticPitchTrim**

> Automatic pitch trim is available in F11 → Flight Controls on the A320 and A380, within simulator Normal Law. It defaults to Off, independently for each aircraft. Manual trim takes priority and latches an override until the pilot switches automatic trim off and on.

> Eight matched initial-trim-error cases showed reduced sustained elevator deflection on both aircraft. With automatic trim, the final six-second mean elevator magnitude was 0.013–0.297° on the A320 and 0.021–0.151° on the A380.

> RelWithDebInfo and all four CTest targets passed. Two runs of the new dynamic suite matched across 159 numerical CSVs. All 729 applicable CSVs in the accepted Airbus disabled-controller regression matched exactly. The full report retains three clearance-guard terminations and describes the limits of the live and deterministic evidence.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusAutomaticPitchTrim_20261228_185430_250.zip
- Review AirbusAutomaticPitchTrim_20261228_185430_250_Review.zip

## AirbusTrimPhaseValidation_20261228_193214_819

**Trim transitions / AirbusAutomaticPitchTrim**

> A gear-out aircraft could continue automatic trim briefly below the 15 m inhibit boundary because clearance was cached at 10 Hz. Three deterministic bounce cases reproduced this while wheel contact was clear. The most pronounced sample was the 350 t A380 at 14.53 m, with a cached 15.03 m clearance and a −0.093°/s THS demand. See ClearanceGateFinding.md for the contemporaneous diagnosis and ClearanceGateBeforeAfter.csv for raw samples.

> The gate now derives intermediate clearance from the sampled terrain elevation and the current aircraft elevation. It also refreshes the terrain query near the active hysteresis boundary. Actual wheel loads remain authoritative at the start of each physics step. The 25 m engage and 15 m inhibit thresholds, fast Normal Law, automatic trim gains, actuator limits, engine and aerodynamic models, mass properties, gear and ground physics remain as calibrated.

- Local reports EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full missing
- Review AirbusTrimPhaseValidation_20261228_193214_819_Review.zip

## AirbusFlareValidation_20261228_195749_287

**Flare eligibility / AirbusFlare**

> The A320 and A380 use a shared pitch-only flare computer. In the normal simulator aircraft preference path the feature defaults to enabled in Normal Law, with a per-aircraft switch in F11 Flight Controls. Direct mode and replay retain their existing paths. No flight-control law state is added to the BIN schema; replay uses the recorded physical surfaces.

> The pitch command crossfades in over 0.60 s and out over 0.45 s. At capture, the current command is used to seed the flare response. The early pilot response and pitch-rate feedback are deliberately conservative approximations, and the existing surface actuator applies its original position and slew limits. The fast load-factor integrator is held while flare supplies most of the pitch command. Alpha, load-factor and pitch priority return authority to the existing flight pitch command. The lateral law, spoiler scheduler and physics remain unmodified.

> The --airbus-flare-validation batch runs the matched flare settings with automatic pitch trim enabled for both. Each pair shares its initial airframe, mass, landing configuration, environment and scripted pilot procedure. Pilot feedback is part of the test driver only. This validates representative pilot response and contact and go-around transitions; it is not a hand-flown comparison, nor a fixed stick-input aerodynamic derivative test.

- Local reports EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full missing
- Review AirbusFlareValidation_20261228_195749_287_Review.zip

## A380IndependentAileronScheduling_20261228_203254_111

**Independent allocation / A380AileronSchedule**

> Two authored outer-span surfaces now receive independent bounded targets in optional A380 Normal Law scheduling. Direct and scheduling-disabled Normal Law retain linked targets. One continuous surface per wing is present in all visual LODs and the aerodynamic geometry. The four absent positions are shown in F11. The setting defaults to Off.

> The RelWithDebInfo validation recorded 209 completed, 2 terminated in the airborne sweep and 20 completed in the matched flight-phase tests. 241 of 241 numerical CSVs matched exactly across two complete runs. Build, CTest, runtime replay results and limitations are detailed in EngineeringReport.md.

> All six OBJ LODs have a single connected left aileron and right aileron. The exterior meshes span approximately 26.48–35.98 m outboard of centreline. The aerodynamic control boundary spans 27.67–35.20 m and controls 5 existing panels per side (51.79 m² left, 51.65 m² right). Panel area measures affected aerodynamic elements. The physical surface footprint is smaller. The solver and exporter reuse the original swept hinges and the existing pair of actual signed angles. The other four positions are shown as unmodelled in F11. The real aircraft's reported droop would change the calibrated high-lift loads, so this implementation retains neutral geometric angles.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full A380IndependentAileronScheduling_20261228_203254_111.zip
- Review A380IndependentAileronScheduling_20261228_203254_111_Review.zip

## A380FlareResponseRefinement_20261228_210713_242

**Flare response / AirbusFlare**

> The light A380 reproduced the 0.050 s main-to-nose interval. Trajectories began separating before the low-height cue and diverged further when aft stick eased. Near level pitch the nose has only 0.20 m clearance above the lowest unloaded main support. The controller and pilot response establish the flat attitude before touchdown, and the geometry explains the short contact interval.

> Three candidate adjustments failed to produce a consistent improvement across pilot patterns and mass. The accepted gains remain in production. The calibration now records the control terms, force contributions and individual wheel loads at 60 Hz.

> The matched matrix recorded 117 completed, 1 pre-touchdown go-around contacted runway or was not reached. The light flare-on go-around commanded at 5 m still contacted the surface roughly 2.42 s after thrust command. Other matched go-arounds cover pre-capture, fully engaged flare, post-main, post-bounce and post-nose requests. The bounce tests retain the contact lockout. Automatic trim stayed held in nominal flare. The 350 t and 500 t high-alpha cases completed, and the archived A380 forced-load case retained its 3.747193 g initial disturbance.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full A380FlareResponseRefinement_20261228_210713_242.zip
- Review A380FlareResponseRefinement_20261228_210713_242_Review.zip

## A380SixSurfaceAileronCalibration_20261228_212935_871

**Six physical surfaces / BA380RigidBody**

> The A380 has two wings with independent inboard, middle and outboard ailerons. Every LOD and both liveries were rendered with the revised geometry. The simulator retains its existing neutral and linked control integration, while an optional allocator targets six actual surfaces and applies a gradual outboard reduction at cruise.

> Neutral high-lift and cruise polars matched exactly, as did the Direct and linked flight summaries. The independent roll tests remained close to the two-surface stage. New v7 BINs store all six actual angles. A v6 file retains its two recorded angles as a linked visual pose.

> Airbus documentation shows three roll surfaces beyond the flaps on each wing. A public measurement of the Airbus scale planform estimates unequal spans of 2, 3 and 4 metres. Those proportions were fitted to the existing skin and hinge line. The visual hinge stations are 26.554, 28.634, 31.753 and 35.913 m outboard in the imported right-wing coordinates. The left line is reflected about the existing mesh centre. The stock hinge goes from (26.554, 6.567, 4.928) to (35.913, 7.795, 9.301) m. Each new hinge uses the corresponding subsegment of that swept line. These are estimated simulator coordinates, not factory hinge-vector data.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full A380SixSurfaceAileronCalibration_20261228_212935_871.zip
- Review A380SixSurfaceAileronCalibration_20261228_212935_871_Review.zip

## SharedAtmosphericWindCalibration_20261228_224736_252

**Wind sampling / Weather**

> 4 aircraft passed the matched-airflow checks. 132 of 132 airborne cases ran to planned completion, and 28 ground probes were executed. Repeat results were {'Byte identical': 175}. See EngineeringReport.md for model and replay limitations.

> Turbulence sums 12 seeded spatial Fourier modes with phase-continuous time evolution and advection. Spatial wave numbers span approximately 0.5/L to 2/L. Each horizontal component has a target ensemble RMS of the set intensity and vertical RMS is 65% as large. The finite spectrum and recurrence are deliberate limitations. See the correlation and RMS CSVs for sampled results.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full SharedAtmosphericWindCalibration_20261228_224736_252.zip
- Review SharedAtmosphericWindCalibration_20261228_224736_252_Review.zip

## HarrierExteriorOptimisation_20261228_232659_280

**Exterior cost and geometry / TrackerAircraftExterior**

> The simulator now uses the ADS-B Flight Tracker Harrier exterior locally when the asset is available. The original OBJ, MTL, and textures remain in place as the fallback. With the Tracker exterior active, the cockpit camera keeps its existing position and the main forward view omits the exterior mesh. The replacement remains visible in exterior cameras and is submitted through the existing shadow and reflection paths.

> The six source meshes are av8.obj through av8_5.obj. Every LOD contains the same 92 named groups and six used material names. The model has native body axes of +X right, +Y up, and −Z forward. A uniform 0.936 visual scale and mesh alignment of (0, 2.08, 0.086) m before scaling align the exterior against the old model. The highest LOD spans about 8.80 m across and 13.47 m lengthwise, compared with 8.73 m and 13.46 m for the original bounds. Local gear and control-surface geometry remains variant-specific. The visual alignment does not move the CG, original camera transforms, contact geometry, or the force application points.

> The deterministic comparison reuses the real production solver and the same pre-change RelWithDebInfo executable. Across 178 comparable CSVs, all 175 numeric files matched byte-for-byte. The three non-identical files contain recorded execution times. The four Harrier 60 Hz trajectories include calm forward approach, crosswind, vertical gust and seeded turbulence. The batch also covers the existing Airbus and SR22 cases. This establishes equality for those numerical cases. A standalone parked/hover/control-doublet matrix and additional Audi dynamics were outside the completed measurements. The shared model loader leaves the established aircraft-specific animation mappings intact.

- Local reports EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierExteriorOptimisation_20261228_232659_280.zip
- Review HarrierExteriorOptimisation_20261228_232659_280_Review.zip

## SharedVirtualWindTunnel_20261229_001202_472

**Read-only measurement / AeroFlow**

> F11 Wind Tunnel adds an isolated fixed-state evaluator and a live read-only flow overlay to all four aircraft. The UI distinguishes production panel data, ambient flow, optional estimated induced flow and recorded wind.

> 18 fixed-state cases. 16/16 byte-identical trajectories. 6/6 repeat CSVs. 175 unchanged stock-to-final numerical files. - 76/76 runtime checks. 56 short onscreen profiler captures. Review the source-linked evidence, the outstanding benchmark matrix and the visual limitations in EngineeringReport.md.

> 18 fixed-state cases exposed the panel geometry and production load samples. The maximum generator reconciliation was 5.5e-10 N and 1.43e-08 NÃ‚Â·m. The maximum strip-to-group discrepancy was 2.34e-09 N and 1.7e-08 NÃ‚Â·m. Local relative velocity reconciled within 8.88e-16 m/s. - The A380 test identified all six aileron sections. The SR22 showed a downstream slipstream contribution at power and none in the tested idle sample. The Harrier includes actual nozzle loads and angles. - 16/16 matched 120-step trajectory pairs were byte-identical with and without diagnostics and field queries. 6/6 diagnostic CSVs matched on repeat. 175 stock-to-revised numerical regression CSVs matched byte-for-byte. The 3 remaining files in that comparison are timing files. - Production field transforms were tested at large ECEF coordinates with heading, pitch, roll, offset angular velocity, wind profile, gust and turbulence. The analytic midpoint checks report displacement and streamline errors. - The baseline RelWithDebInfo build passed five original CTests. The final logs include the new deterministic test, native recording round-trip, ground physics, mass properties, atmospheric and Airbus flight-control checks. Aerodynamics, engine models and flight-control gains remain at the accepted baseline.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full SharedVirtualWindTunnel_20261229_001202_472.zip
- Review SharedVirtualWindTunnel_20261229_001202_472_Review.zip

## HarrierStage1DragSingularity_20261229_095216_432

**Singularity removal / HarrierProfileDrag**

> The original singularity was reproduced at -127.736 MN. The Harrier profile drag path now preserves positive drag through the old crossing and publishes its vector and air-relative power to F11. All intermediate magnitudes and guard outcomes are retained in the engineering evidence.

> Harrier wing, horizontal-tail and fin generators use a non-negative, sign-independent profile coefficient mapping. Its positive branch matches the old positive-CL mapping below Mach 0.90. It preserves the original polar interpolation, flap multiplier, projected sectional pressure, application points, induced-drag equation and intrinsic moment equation. At zero speed the dynamic pressure makes the profile load zero. See MathematicalDerivation.md for the equations and limits.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierStage1DragSingularity_20261229_095216_432.zip
- Review HarrierStage1DragSingularity_20261229_095216_432_Review.zip

## HarrierStage2ConventionalAerodynamics_20261229_104107_787

**Conventional wing and tail / HarrierConventionalAerodynamics**

> The Harrier now uses full section incidence, a bounded separated-flow estimate, independent flap increments, full-planform stabilator orientation and a paired wing-to-tail wake. Profile drag stays passive and the hover propulsion balance remains at the Stage 1 reference.

> {'identical': 94, 'wall-clock excluded': 1} in the deterministic comparison. - {'identical': 1244, 'wall-clock excluded': 4, 'differs': 7} in cross-aircraft validation. - {'PASS': 95} in scripted runtime checks. - The 100 m/s clean cruise and 90 m/s approach converged. The exact historical 80.26 m/s three-degree approach lacks an equilibrium in the tested solver and sweep. Roll imbalance and unresolved hover instability remain visible.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierStage2ConventionalAerodynamics_20261229_104107_787.zip
- Review HarrierStage2ConventionalAerodynamics_20261229_104107_787_Review.zip

## HarrierStage3LateralEquilibrium_20261229_125055_260

**Hinge correction and six-axis trim / HarrierRigidBody**

> The inherited lateral CG explains the main static imbalance, while duplicate aileron and rudder hinge rotations separately inflated control effectiveness. The production corrections are confined to those aerodynamic hinges. The CG is retained.

> Forward_CleanTrim at 60 Hz: Completed after 180 s. Peak absolute bank 69.46°, maximum absolute sideslip 0.27°, TAS change +40.53 m/s. - Approach_90 at 60 Hz: Completed after 60 s. Peak absolute bank 3.37°, maximum absolute sideslip 0.41°, TAS change -1.04 m/s.

> The aileron and rudder rotation had a separate implementation defect. Each control boundary applied its chord-weighted hinge rotation and the independent control applied an extra generic half-chord rotation. The generic rotation has been removed for these Harrier controls and each panel restores its built neutral normal. The already-correct parent stabilator and translating high-lift paths retain their separate behaviour. The matched control sweeps show substantially lower roll and yaw authority following removal of the duplicate rotation. The hydraulic step remains 2.667° per 1/60 s, consistent with the existing 160°/s rate. Maximum measured neutral-return normal and moment errors were 0 and 0 N·m.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierStage3LateralEquilibrium_20261229_125055_260.zip
- Review HarrierStage3LateralEquilibrium_20261229_125055_260_Review.zip

## HarrierStage4NozzleDynamics_20261229_132413_466

**Vectoring and balance / HarrierRigidBody**

> Stage 4 synchronises the legacy reaction-bleed authority with actual nozzle travel. The fixed-state main-nozzle geometry, thrust curve, mass properties and conventional aerodynamics retain their Stage 3 calibration. The first diagnostic deployment step now allocates 0.147 kN to reaction demand at 1.167° actual.

> The 105 kN input is the nominal simulator Pegasus rating. Pressure, ISA temperature, local air-relative speed and N1 determine the available and applied values. The stage made no thrust-profile, idle or spool changes. The main stations are X ±1.13 m, Y 1.92 m, Z −0.91 m at the front and X ±0.91 m, Y 1.75 m, Z +0.94 m at the rear. The independent exterior transform uses a different scale and alignment. Main nozzles use approximately equal fractions of remaining thrust after reaction draw. The measured fractional allocation at the vertical reference was Front left 25.000001%, Front right 24.999750%, Rear left 25.000125%, Rear right 25.000125%.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierStage4NozzleDynamics_20261229_132413_466.zip
- Review HarrierStage4NozzleDynamics_20261229_132413_466_Review.zip

## HarrierStage5ReactionControl_20261229_140535_812

**Bleed control / HarrierReactionControl**

> Stage 5 fixes timestep-dependent held commands, ground-speed-dependent authority and sequential starvation in combined-axis requests. Neutral roll delivers 3.350 kN at each tested timestep. Equal airspeed gives equal reaction authority as wind changes ground speed. The unassisted hover remains guard-limited after 9.22 s.

> See EngineeringReport.md for the matched comparisons and runtime coverage.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierStage5ReactionControl_20261229_140535_812.zip
- Review HarrierStage5ReactionControl_20261229_140535_812_Review.zip

## HarrierStage6AttitudeStabilisation_20261229_165426_149

**Damping and thrust budget / HarrierAssistance**

> The new optional modes improve attitude response where reaction authority is sufficient. Stage 5 remains the startup mode. There were 145 revised trajectories with outcomes {'Attitude guard': 8, 'Completed': 137}. The headroom policy uses projected vertical force and can restrict reaction response. It cannot guarantee stationary hover.

> There are 145 revised trajectories. Outcomes were {'Attitude guard': 8, 'Completed': 137}. 50 encountered allocation saturation. Fixed-state validation includes 7,000/8,000/8,800 kg, idle, full throttle, airspeed gate and forward-nozzle checks. The maximum observed dynamic budget difference was 0.02886 N. The maximum propulsion moment reconciliation difference was 2.97e-10 N·m.

> The managed attitude cases below use matched physical-duration commands at 30, 60, 120 and 240 Hz.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierStage6AttitudeStabilisation_20261229_165426_149.zip
- Review HarrierStage6AttitudeStabilisation_20261229_165426_149_Review.zip

## HarrierStage7HoverLanding_20261229_190820_286

**Position and landing / HarrierHover**

> The outer controller adds opt-in vertical speed, altitude, hover and vertical landing modes. Stage 5 remains default. The final suite produced 51 assisted trajectories with outcomes {'Completed': 51}. Acceptance columns separate attitude, speed, altitude, position and touchdown. Review the heavy and high-altitude authority limits and the bounce traces before drawing conclusions about operational capability.

> 360 fixed-state Stage 6 samples established the before-change envelope. The full-throttle 8,000 kg tilted test had +10.18 kN vertical margin at 300 m and −1.14 kN at 1,500 m. Additional rotational margin varied with attitude and thrust. The maximum elapsed-trajectory scalar budget discrepancy was 0.02975 N. See HoverAuthorityAssessment.md for the detailed force projection and the remaining moment error.

> Stage1DragRegression — {'Identical': 2} - Stage2AerodynamicRegression — {'Identical': 94, 'Wall-clock excluded': 1} - Stage3LateralRegression — {'Identical': 64, 'Wall-clock excluded': 1} - Stage4NozzleRegression — {'Identical': 23, 'Wall-clock excluded': 1} - Stage5ReactionRegression — {'Identical': 47, 'Wall-clock excluded': 1} - Stage6AttitudeRegression — {'Identical': 147, 'Wall-clock excluded': 1} - DisabledControllerRegression — {'Identical': 147, 'Wall-clock excluded': 1} - HoverAuthorityRegression — {'Identical': 1} - CrossAircraftRegression — {'Identical': 1251, 'Wall-clock excluded': 4} - DeterminismComparison — {'Identical': 91, 'Wall-clock excluded': 1} - ReplayIsolationNumericalRegression — {'Identical': 91, 'Wall-clock excluded': 1}

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierStage7HoverLanding_20261229_190820_286.zip
- Review HarrierStage7HoverLanding_20261229_190820_286_Review.zip

## HarrierStage8VTOLTransition_20261229_204344_514

**Authority blending / HarrierTransition**

> An opt-in allocator splits a single moment demand across per-axis authority estimates. Stage 5 remains the default. The existing engine, physical nozzles and hydraulics deliver the forces. The original common baseline matched 44/44 trajectories over all archived CSV fields. Revised outcomes were {'completed': 28, 'attitude or rate guard': 32, 'ground buffer': 4}. Matched repeat results were {'Identical': 66}. Maximum scalar thrust residual was 0.02760 N.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierStage8VTOLTransition_20261229_204344_514.zip
- Review HarrierStage8VTOLTransition_20261229_204344_514_Review.zip

## HarrierStage8BTransitionValidation_20261229_214428_882

**Equilibrium handover / HarrierTransition**

> Stage 8A reproduced across all 132 archived enabled and disabled numerical CSVs. All 16 original launches were outside equilibrium tolerances. One targeted fix releases the outer hover attitude reference when it relinquishes control to Stage 8 inner attitude hold. Historical run outcomes are {'completed': 28, 'attitude or rate guard': 32, 'ground buffer': 4}. A timed run does not establish a successful forward-to-hover or hover-to-forward transition.

> The original scripts are unbalanced engineering disturbances. Their fixed lever and nozzle schedule can remove support faster than aerodynamic lift develops. At 3.10 s in the 60 Hz reverse run, the production accumulator measured 18.62 kN from main nozzles, 0.08 kN from reactions, 0.35 kN from aerodynamics, and -59.42 kN net after gravity and other loads. The largest recorded shared thrust reconciliation residual was 0.02666 N. The handover fix preserves Stage 5 as the default and changes neither the physical engine nor the accepted Stage 7 logic when Stage 8 is off.

> The matched clean, 100 m/s, 60 Hz launch began with 0.002078 N force and 0.016441 N·m moment norms. At six seconds, the Stage 5 reference was at 1000.027 m with 0.192 N·m moment norm. Stage 8 was at 982.666 m with 94.329 N·m. The elevator moved from -2.436° to -1.435° under Stage 8.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierStage8BTransitionValidation_20261229_214428_882.zip
- Review HarrierStage8BTransitionValidation_20261229_214428_882_Review.zip

## HarrierStage9GroundEffectSuspension_20261230_001055_117

**Ground response / HarrierGroundEffect**

> The accepted baseline measured 258 identical numerical CSVs. The large legacy peaks were caused by the chassis bottom-out impulse. Harrier now uses the shared terrain-relative tyre solver and a progressive unilateral suspension stop. The archived high-clearance hover and the ground-contact findings are reported separately. Desktop simulator behaviour does not establish real Harrier performance.

> The legacy second hard-stop contribution applied a positive chassis force equivalent to channel mass times inward contact velocity divided by the per-contact scheduler step. This accounted for 568.9 kN of the 601.9 kN bounce peak and 1,072.0 kN of the 1,153.1 kN ground-inhibition peak. They were measured with the original scripts. The revised wheel path uses terrain-relative velocity, a unilateral spring and damper, and a continuously engaged progressive stop. Strut pose is limited to authored travel. Additional deformation is a compliant stop displacement, without an instantaneous chassis velocity correction or a force ceiling on Harrier wheels.

> The sweep covered 70 matched conditions. Maximum induced drag removed was 2061.4 N. Force and moment closure residuals peaked at 5.8e-11 N and 2.8e-11 N·m. The frozen force sweep uses a dedicated aerodynamic datum independent of wheel and airframe contact. Early fixture attempts used the same low sloping datum for contact at zero elapsed time, so the legacy scrape impulse could produce a non-finite wrench. The failed attempts are retained. Integrated testing keeps the contact model engaged.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full HarrierStage9GroundEffectSuspension_20261230_001055_117.zip
- Review HarrierStage9GroundEffectSuspension_20261230_001055_117_Review.zip

## AirbusAutopilotStage1_20261230_120756_319

**Command arbitration / AirbusAutopilot**

> Stage 1 captures pitch and bank for development tests. Select Normal Law explicitly in F11 Flight Controls, centre the controls, then choose Capture attitude. Use Disconnect AP or Backspace in the simulator to release. Pilot throttle remains essential.

> RelWithDebInfo built successfully. All 18 CTests passed including the new lifecycle test. Two independent runs of --autopilot-stage1 produced 163 completed cases each, no skips and no flight-guard termination. All 164 numerical CSVs were byte-identical by SHA-256. Wall time is separate. Across 25 disabled-mode or cross-aircraft regression suites 3,299 files matched exactly, with 14 timing tables excluded. These include Harrier Stage 9 off, on and sweep outputs. No numerical change was found in compared baseline data. See CrossAircraftRegression and Comparisons for exact coverage. Later harness additions measured controller timing and retried runtime input without changing production guidance.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusAutopilotStage1_20261230_120756_319.zip
- Review AirbusAutopilotStage1_20261230_120756_319_Review.zip

## AirbusAutopilotStage2_20261230_124208_286

**Path requests / AirbusGuidance**

> Selected guidance is ready for continued simulator development with pilot-managed power. It is unsuitable for unattended energy management. Direct remains the default and AP starts off. In F11 select Normal Law, engage AP, then select either axis independently. Use V/S + arm ALT for a target altitude. No autothrust, managed navigation, flight director, ILS or landing logic was added.

> At light cruise a selected 25 degree turn finished within 0.01 degrees on each aircraft. Altitude hold in that turn temporarily departed by 27.46 m on the A320 and 33.56 m on the A380. Wings-level 180 s altitude errors were 0.24 and 1.06 m respectively. An 8 m/s crosswind required headings around 346 degrees to maintain track 348 TRUE. Both 100 m climb captures entered hold within 64 s of the start.

> All 19 CTests passed. Stage 1 reproduced 164 numerical files before and after. All 3,299 regression comparisons, 187 primary repeats and 16 supplemental repeats matched byte for byte. The four final scripted simulator runs passed 120 checks. Eight video exports decoded. Hardware interaction remains untested. See EngineeringReport.md for latency measurements, remaining coverage gaps and Stage 3 priorities.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusAutopilotStage2_20261230_124208_286.zip
- Review AirbusAutopilotStage2_20261230_124208_286_Review.zip

## AirbusAutothrustStage3_20261230_214944_960

**Selected thrust / AirbusAutothrust**

> Both Airbus aircraft use the same optional autothrust computer. It selects calibrated speed or Mach independently of AP. No engine map, aerodynamic data, trim gain, path gain, flight guard or recording schema was changed.

> The 62,500 kg A320 CONF 3 hold previously accelerated from 70.48 to 84.02 m/s at the successful fixed +22 point power step. It now finished at 70.40 m/s with 0.287 kt settled RMS and 2.66 m absolute altitude error. All three heavy A320 automatic objectives passed. All 19 level holds and all 15 descent references met the declared criteria. A380 high-altitude acceleration and climb were thrust limited.

> 330 primary trials produced 324 completions and six guard stops. 187 met combined tracking criteria and eight met speed-only criteria in manual Normal Law. All 331 numerical files matched on repeat. All 20 final CTests passed, together with preservation of 164 Stage 1, 187 Stage 2 and 3,299 cross-suite numerical files. Four final GUI runs passed 148 scripted checks. All eight exports decoded.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusAutothrustStage3_20261230_214944_960.zip
- Review AirbusAutothrustStage3_20261230_214944_960_Review.zip

## AirbusAutothrustStage3B_20261230_223329_669

**Energy constraints / AirbusAutothrust**

> Decision — Further targeted investigation required before moving to Stage 4.

> The optional coordination prevented the archived light A320 low-energy departure in this test. Minimum speed increased from 75.02 to 105.44 kt, peak alpha fell from 18.77° to 7.67° and peak pitch fell from 45.38° to 10.52°. Minimum margin over VLS was just 0.37 kt. The AP remained engaged by giving up climb demand for about 80 s. This is prevention on one trajectory. No automatic recovery following a disconnect was added.

> The original AP exit at 18.133 s was a pressure gate shared with automatic trim. Data were valid. Centred manual Normal Law calls for one g. The existing integrator reached its limit as thrust pitch moment rose and dynamic pressure declined. Protection was active but achieved load did not follow the protected command. See the tick traces, component attribution and thrust probes.

> Starting HEAD 579e00c on master. Git status was clean. Results use the installed Qt 6 MSVC RelWithDebInfo simulator and production dynamics. The accepted AirbusAutothrustStage3_20261230_214944_960 archive was read directly for 331 original hashes. Before matched all. Exact is the final disabled-mode replay of that numerical suite. Original Stage 1 and Stage 2 comparison directories are referenced in tests/report_airbus_energy.py. The aero, engine map, mass, gear, wind, trim gains, Normal Law, protections and recording format were not changed.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusAutothrustStage3B_20261230_223329_669.zip
- Review AirbusAutothrustStage3B_20261230_223329_669_Review.zip

## AirbusAutothrustStage3C_20261230_234851_221

**Pressure reserve / AirbusAutothrust**

> Ready for Stage 4 with explicitly documented limitations.** Proceed with simulator interface work, preserving the opt-in status of energy management. Do not rely on automatic recovery after loss of flight-path control.

> The revised A320 pressure margin is 144.25 Pa, up from 1.67 Pa in the primary case. Ground-relative launches from 5 to 7 m/s tailwind all remain above the gate. With 6 m/s the selected 109.53 kt is retained and the effective reference is about 112.47 kt. Minimum VLS margin rises from 0.37 to 4.47 kt. The 90 s height shortfall of 14.42 m falls to about 1.06 m absolute error at 180 s. In a separate case with AP cancelled at 12 s the aircraft still reaches 74.84 kt and 45.29° nose up. This is the most important outstanding limitation.

> The primary matrix has 490 trajectories, including 15 guard terminations. All 639 repeat comparisons were byte-identical. All 20 CTests passed. The 19 holds, 15 glides, four speed-mode transfers and heavy A320 hold, turn and climb were preserved. Earlier-suite differences were diagnostic reason text. All 3,299 cross-aircraft numerical comparisons matched. Runtime evidence includes actual controller-driven low and high energy indications on both aircraft, reopened native recordings and eight decoded cockpit and exterior exports. See EngineeringReport and the manifests for failed attempts and scope.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusAutothrustStage3C_20261230_234851_221.zip
- Review AirbusAutothrustStage3C_20261230_234851_221_Review.zip

## AirbusAutopilotStage4_20261231_090426_328

**Interactive shared avionics / AirbusFCU**

> Ready for manual desktop simulator evaluation with documented limits. All 21 CTests passed. All 80 Stage 4 trajectories completed. All 40 physical comparisons matched byte for byte, including eight manual FD isolation pairs. All 83 numerical files repeated exactly. The primary Stage 3C matrix retained its 475 completions and 15 guard terminations. Scripted aircraft checks passed 285/285 in the selected final runtime sequences. See Limitations.md before evaluating. Start with FCUInteractionGuide.md.

> FD only measured 40.33 FPS in a separate short run. Median read-only presentation cost was 6.50 µs and the complete FCU submission took 49.90 µs. The 1792 sampled frames had 6 FCU repaints/uploads and 0 FCU texture allocations after warm-up. The rotating CPU-only raster probe at 1024 square gave median 11.948 ms base, 11.985 ms with FMA, 12.920 ms with FD too. The base includes the existing law notice. These are noisy CPU measurements, excluding GPU completion. Small or negative differences do not establish savings. Paused Chase and moving cockpit samples are included as observations. Different recording timelines, frame sizes and concurrent regression work in early smoke runs prevent a controlled replay cost attribution. In combined flight the observed median PFD repaint changed from 8.12 to 10.26 ms, engine repaint from 1.21 to 1.92 ms and physics from 0.40 to 0.55 ms. Combined frame p95 increased from 26.45 to 32.04 ms. The slowdown also appears in unrelated engine and physics timings, so the runs cannot isolate its cause. The additional FCU command submission median is much smaller. No separate matched enlarged-display benchmark or A380 before/after live benchmark was obtained.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence unresolved in summary evidence
- Full AirbusAutopilotStage4_20261231_090426_328.zip
- Review AirbusAutopilotStage4_20261231_090426_328_Review.zip

## AirbusStage4BLongitudinalProtection_20261231_095620_962

**Experimental unloading / AirbusFlightControl**

> The A320 90 s disconnect case improved from 74.84 to 91.90 kt minimum CAS and 18.61° to 9.91° peak alpha. Extending it to 180 s exposed 14.96° alpha, 42.81° pitch and 135.87 s below VLS despite the revised controller. The original trajectory departed more severely. Neither settled. Engine pitch-up, trim bias and a load ceiling that acts late explain why following the commanded elevator did not ensure recovery. The extra unloading is opt-in for engineering comparison. Leave it disabled for ordinary use and defer Stage 5.

> All 21 CTests passed. All 230 repeat files matched. Both settings completed 104 of 111 cases with the same seven clearance stops. 172 scripted runtime checks passed, and eight MP4s decoded. No hardware testing. Read the engineering report, candidate comparison and limitations before interpreting these figures.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence FinalExecutable.txt C695B2E7696CD77552F35B3309FA41CB5AD66150AB8E0E730FE3B7E5AF0731A2
- Full AirbusStage4BLongitudinalProtection_20261231_095620_962.zip
- Review AirbusStage4BLongitudinalProtection_20261231_095620_962_Review.zip

## AirbusStage4CLongitudinalRecovery_20261231_103530_064

**Sustained recovery trials / AirbusFlightControl**

> Decision C. Further longitudinal investigation required.** The accepted Stage 4 controller remains the default comparator. Both refinements are opt-in diagnostics. Do not enable C for general flight evaluation.

> In the 300 s deliberate AP withdrawal, A320 minimum CAS improved from Stage 4B 72.05 kt to 103.85 kt and peak pitch fell from 42.81 to 9.68 degrees. The aircraft missed the final 30 s criterion and throttle variation limit. A380 minimum CAS improved from 117.72 to 137.28 kt and peak pitch fell from 18.92 to 5.53 degrees. It finished below VLS. Both retained manual flight with independent autothrust.

> Two extra matched forward-input cases hit the terrain guard. In the 350 t A380 bounce the peak load sample increased from 5.51 to 36.16 g. No candidate is accepted for default use. Prioritise airborne rebound inhibition, pilot handover and long-period damping before Stage 5. Do not change physical contact limits to make this trial pass.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence EngineeringReport.md 9EA2A9CCD7F44C61CD10E71316CE321EA704711DE79BA02BD8B4933F5F43972A
- Full AirbusStage4CLongitudinalRecovery_20261231_103530_064.zip
- Review AirbusStage4CLongitudinalRecovery_20261231_103530_064_Review.zip

## AirbusStage4DRecoveryHandover_20261231_111747_116

**Rebound handover / AirbusFlightControl**

> Keep Stage 4 as the default. Stage 4D fixes the premature release of experimental unloading inhibition during rebound. It does not demonstrate sustained recovery on either historical aircraft, and the legacy off-centre body contact remains highly sensitive to timestep. Do not use this result to clear Stage 5 ILS.

> The 350 t A380 peak sensor value changed from 36.16 to 5.51 g in the historical 60 Hz launch. The same enabled controller reached 27.60 g at 240 Hz. The original event included a real pod impact and a separate force-cache measurement error. A corrected feedback trial introduced a new severe bounce at 500 t and lost clearance on the A320. The correction remains isolated.

> The original high launches remain separate. The new fixture solves an air-relative dynamic pressure match using density ratio, tailwind 6 m/s and the approach path angle, then re-solves trim at 1,500 m. First valid pressure was 1,909.151 Pa for A320 and 3,110.541 Pa for A380, within 0.00001 Pa of their historical launches. CAS differed slightly, TAS increased and the atmospheric pressure, Mach and engine operating point differ. Both AP engagement and deliberate withdrawal were observed. At 600 s Stage 4D margins were +3.30 and −0.10 kt. Neither met the final window. Minimum clearances were 1,322 and 1,447 m. Removing the low starting altitude did not produce stable release.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence EngineeringReport.md E04600104B25822A1AACF5D3FFCE63DDF9BB0831D8A274B47F9E654307BCD5F8
- Full AirbusStage4DRecoveryHandover_20261231_111747_116.zip
- Review AirbusStage4DRecoveryHandover_20261231_111747_116_Review.zip

## AirbusStage4EForceCacheMeasurement_20261231_120540_888

**Wrench frame correction / ForceMeasurement**

> Accept the measurement correction with limitations. Retain legacy control feedback. Investigate contact physics in Stage 4F.

> At the historical A380 impact, the same physical solve gave 36.160 g legacy, 40.553 g final branch and 15.128 g averaged over the interval in ending body axes. World force is now explicitly published after stack restoration. The branch orientation travels with the sample. The contact impulse is real.

> 22/22 CTests, 1,068 analytical checks, 813 repeat matches and 6888 exact historical matches. Exclusions were 21 timing tables and 1 identical row multiset. No unclassified CSV changes. See EngineeringReport for limits and the failed runtime attempts.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence Executable.sha256 4F6989724B4F8C33929874CD424DE70D7481BBCE72CBD531697B5C6847D28651
- Full AirbusStage4EForceCacheMeasurement_20261231_120540_888.zip
- Review AirbusStage4EForceCacheMeasurement_20261231_120540_888_Review.zip

## AirbusStage4FStructuralContact_20261231_130331_050

**Impulse audit / StructuralContact**

> Retain the Stage 4E production contact law and legacy feedback. Do not proceed to Stage 4G feedback migration yet. The angular limiter breaks the single-contact impulse assumption. The existing channel mass overestimates isolated outer-pod mass but can underestimate inner-pod mass. Changing that number alone worsens some penetration and timestep results. The softer alternative suppresses the peak while increasing repeated impacts.

> The A380 strike was replicated down to the integration leaf. The complete 46.15 s interval produced 891,579 N s net impulse and measured 1.20730 MN m s angular momentum change against 19.44841 MN m s raw. All 23 tests passed. Of 6,910 historical files, 6,888 matched, 21 are timing outputs and one has a different row order. Eight supplemental flight guards and failed runtime attempts remain visible. Read CandidateComparison, KnownLimitations and the local interactive ImpactTimeline.html together.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence Executable.sha256 EA518A0A8CFFB19876E977E8C2659D22AB2BD541D7A0D64C2F64F832767DF82D
- Full AirbusStage4FStructuralContact_20261231_130331_050.zip
- Review AirbusStage4FStructuralContact_20261231_130331_050_Review.zip

## CircularRunwayStage4FB_20261231_135547_432

**Surface and normal correction / CircularSurface**

> For desktop simulation only. Accept the **circular surface correction with limitations**. Keep the existing Audi tyre model in normal driving pending a contact work and grip review. No change to aircraft calibration or Stage 4F structural stops.

> The 54 m/s clockwise trial changed from a screen stop at 0.592 lap to 1.066 laps with 0.146 m RMS radial error. The reverse direction achieved 0.145 m. Peak measured orientation error dropped from 0.461° to 0.0000053°. Six lap cases met the motion screen. The standard Audi reached 1.414 times the reference grip disk. Aircraft departures and landings remain unvalidated.

> RelWithDebInfo F2934DD4C3FB93CA9B5EF878A03F4870F6D9A3901BA99B455527B482EFB2595F. All 24 CTests passed. All 25 deterministic numerical comparisons matched. Final regression against the Stage 4F inventory yielded 7182 MATCH, 21 Timing, 1 Row order. See TestManifest for the interrupted first attempts. No SDK, commit or push changes.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence Executable.txt F2934DD4C3FB93CA9B5EF878A03F4870F6D9A3901BA99B455527B482EFB2595F
- Full CircularRunwayStage4FB_20261231_135547_432.zip
- Review CircularRunwayStage4FB_20261231_135547_432_Review.zip

## VehicleWheelPhysicsStage4FC_20261231_151009_094

**Tyre diagnostics and brake protocol / WheelStudy**

> Decision. Retain the accepted production tyre equations for compatibility. Accept the single-switch braking test correction and the new measurements. Keep the coupled model diagnostic-only. Defer production integration of Stage 4F-A.** Isolated structural research can proceed with the wheel and non-wheel impulses separated.

> For the 60 Hz reference ring coast the four wheel discrepancies have RMS 3.48 to 5.10 N s. Longitudinal force reverses 2,692 to 2,694 times over 2,700 leaves per wheel. With model 5 the RMS is below 8e-8 N s at CSV precision and there are 31 to 59 sign changes. The straight synthetic coast gives independent evidence of genuine energy creation without steering, road banking or driver work. EnergyAccounting and ImpulseDetail document the limits of the ledger. The sign of a chassis-only power sample cannot answer the passivity question.

> Start with RootCauseAnalysis, BrakingTimestepAnalysis, EnergyAccounting, AircraftGroundHandling, CandidateComparison, RegressionReview and PerformanceReport. OperatingGuide explains F11, the explorer and reproduction. ReviewData contains selected unmodified raw rows. FullOnly.txt identifies evidence confined to the full archive. SHA256SUMS.txt covers all payload entries except itself. ArchiveVerification.json sits alongside the reports outside the archives to avoid self-reference. The two archive hashes cover their embedded manifests.

- Local reports ExecutiveSummary.md, EngineeringReport.md
- Executable evidence ExecutableIdentity.csv 5a0aafdd7c987364b4f62d0e72ba49a13ca9eea985d112fadd08110643af9fb4
- Full VehicleWheelPhysicsStage4FC_20261231_151009_094.zip
- Review VehicleWheelPhysicsStage4FC_20261231_151009_094_Review.zip

## Stage 4F-A • 2026-12-31

From documentation commit 1364d1b, reproduced 18 archived structural controls on shared columns. All 294 final legacy control CSVs matched the starting executable. Across 72 lab trajectories, 933289 integration leaves were accounted for and 296 repeat CSVs matched. The 350 t 60 Hz D result reduced biased depression from 0.209 to 0.126 m and episodes from nine to five. Severe 300 t peaks and rate sensitivity prevent promotion. Evidence is under build/calibration-results/StructuralContactStage4FA_20261231_171344_247. See [handover](../SESSION_HANDOVER.md) for identity and scope.

## Stage 4F-D wheel results

The 4F-A image reproduced the 4F-C passive defect and single-switch inputs before wheel changes. Final 4F-D ran 81 finite cases twice with reversed policy order, 243 matching numerical groups and 40 wheel-order comparisons. In G the 60 Hz full brake reached 0.5 m/s after 108.47 m on the ring and 87.22 m on the flat. Two laps each way at 54 m/s yielded 0.227 m RMS. No promotion. Results are under build/calibration-results/VehicleWheelDynamicsStage4FD_20261231_191200_835. See [handover](../SESSION_HANDOVER.md).

## VehicleStaticFrictionStage4FE_20261231_203237_075

Read EngineeringReport.md and ArchiveVerification.json under the named local results directory. Preserved 4F-D baseline, independent 2D reference, inclined planes, prescribed equilibrium, 13 circular bands, moving supports, contact permutations, 29 CTests and real desktop controls. Four aircraft historical creep values reproduced. Two ordered full vehicle passes matched all 20 numerical files. See [handover](../SESSION_HANDOVER.md) for executable identities and limitations.

## 4F-L • 2027-01-01

D:\FlightSimulator\calibration-results\VehicleLoopStage4FL_20270101_084147_425 records the recovered loop, comparison geometry, ballistic controls and impacts. Final executable 7a016b88712354ea6f2c407158b2ae12d15cf6a588d313be4562f389c74fe47c, 30/30 CTests. Compare both runs and read the failures before using any threshold. Preserve the historical local inventories. See [handover](../SESSION_HANDOVER.md).

## 2027-01-01 • Split historical storage

The owner stopped the long bulk transfer and accepted split storage before 4F-D2. All 279 historical ZIPs remain on C: and have verified D: replicas. The [archive index](ARCHIVE_INDEX.csv) points to the Toshiba copies. Of 142,185 source files, 3,342 have direct copies and 49,891 more have exact-path members in those ZIPs. Removed 35,758 duplicate CSV/BIN extracts (93,900,694,000 bytes) only after both copies passed verification. 88,952 original paths are local-only. Within that set, 10,317 files (23,629,355,790 bytes) lack any verified external content match. Do not remove them. The D: tree is incomplete. Restore via the kit or read retained C: originals. Do not restart bulk migration without a new request. All 30 CTests, isolated normal launch, unavailable-root launch and EGLL/LXGB smoke tests passed. Physical disconnection was not tested.

Base 09bae2d8d4a07cbd1af946f21d0d66449b88ee69. Reports in D:\FlightSimulator\storage-migration\20270101_092440_059. Use [restoration instructions](STORAGE_MANAGEMENT.md). Historical comparators and calibration outputs remain unchanged.

## 2027-01-01 • Hybrid storage validation

The infrastructure-only demo HybridStorageDemo_20270101_105839_547 matches 780 archived 4F-L motion rows on two passes. All 178 files verified after transfer. Four 4F-B reference files matched between offline and direct Toshiba jobs. See [current handover](../SESSION_HANDOVER.md). No vehicle baseline changed.

## 2027-01-01 • 4F-D2

VehicleBrakeDynamicsStage4FD2_20270101_111817_021 on the verified external volume. [Summary and executable](../SESSION_HANDOVER.md). 632 primary road cases plus 106 supplemental cases, loop brackets, regressions, media and failure evidence. Historical 58% rear lock on the plane was reproduced. Continuous inversion survived the inertia reduction at higher speed. No production promotion.

## 4F-F • IntegratedContactStage4FF

IntegratedContactStage4FF_20270101_122359_407 compares A/C/H/D legacy controls, J/S joint strike paths, the 22-case fixed-basis rig and Audi proving modes 6/8/9/10/11. Build and evidence identities in [handover](../SESSION_HANDOVER.md). Heavy stress and pilot comparisons do not replace production acceptance.

## 4F-G • VehicleABSStage4FG_20270101_140629_880

Managed AUTO external. 33/33 CTests. Two 601-case executions and 106 reversed cases with 522 exact comparisons and 107 timing differences. Physical contact order was separately reversed. Review MatrixSummary.csv, DifferentialSummary.csv, ContactOrder.csv and the failure videos. RelWithDebInfo 17ff89470a2fc2d5b14e661573c0bce6f0a1743ea9522f3caf0b3523a6743163. The [archive index](ARCHIVE_INDEX.csv) records the Full and Review hashes. Offline cache verified 128/128 after adding 13 Review members. Preserve the earlier scratch startup failures and the preliminary timing overlap. See [handover](../SESSION_HANDOVER.md).

## Stage 4F-H • rotation

RigidBodyRotationStage4FH_20270101_151339_457 compared R0–R7, two maths libraries and direct C++ vehicle calibrations. See the handover and ARCHIVE_INDEX.csv. The historical Python drift was reproduced directly.

## 4F-H2 mathematics migration

PhysicsGLMMigrationStage4FH2_20270101_162022_040 measured actual body updates with M0/M1/M2. 12,207 policy probes and 2,829 matched configurations. See [handover](../SESSION_HANDOVER.md) for identity. Retain all structural divergence evidence.


## Stage 4F-I update

Standard job `SuspensionFixedTimestepStage4FI_20270101_171710_904` reproduced the 4F-F failures. The paired 180 Hz rig avoided all parking caps but left drop losses. See the [study](../physics/SUSPENSION_TIMING.md).

## Stage 4F-J review

Standard. Managed external job `StructuralContactStage4FJ_20270101_174904_435`, adjacent Full and Review ZIPs and verification receipt. 41/41 CTests. Matched 320 Stage I files with five timing differences. Preserve the 300 t and coarse-road failures. See [contact](../physics/STRUCTURAL_CONTACT.md).

### K3 Audi presentation addendum

K3 FrameAudit supplement includes 18 live probe traces, Film and final targeted A320 B3 and Audi comparisons. FinalReplay.csv shows 13 exact plus Schedule differing only in ns. Earlier K3 mechanics archives remain intact.
