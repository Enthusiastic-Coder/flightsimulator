# Baseline selection

## Stage 4G-C2 • 2027-01-02

Unmodified F0 handover matched all 163 historical telemetry files on the comparison build, including 13 guard terminations. This is compatibility evidence. Original F4 A320 withdrawal terminates at 102.67 s. SR22 1400 kg, 2400 m, 85 m/s, −0.01 rad/s, 180 Hz from six-axis equilibrium ends at −0.0587 degrees bank after 300 s. See [equilibrium and laboratory guide](../physics/GEOMETRY_C2.md).

## Stage 4G-C • 2027-01-02

59/59 CTests. 163/163 historical handover traces exact including 13 terminations. Archive defines regression evidence only. See [study](../physics/GEOMETRY_STUDY.md).


## Stage 4G-B • 2027-01-02

No controller migration. Stage 4G F0/F4/F5 baseline reproduced exactly across 270 numerical flight CSVs. Final F4 25° turns reached 13.890625 and 14.5224609375 m peak excursions. See [4G-B](../systems/LONGITUDINAL_RECOVERY.md).


## Stage 4G experimental review

Retain production F0. F4 analytical results and deterministic repeats are diagnostic references. The improved turns do not establish sustained recovery. Use the [force measurement reference](../physics/FORCE_MEASUREMENT.md).

## 4F-K3A experimental review

Keep K2 M2/R0/T0. Accept K3A discrete elastic work and frozen disk optimality as analytical regressions only. Preserve the SDK-M1 compatibility comparator.

## SDK-M1 review

Retain archived K0 against original SDK only. Historical H2 matrix probe SHA-256 remains identical in the corrected build. K2 production settings unchanged.

## Stage 4F-K3 review

Keep K2 defaults and K2 numerical controls. Use the K3 Review tables as reproducible research references only. The 301.448 g historical leaf and 6.102 g window are distinct. Do not adopt B3 as a replacement baseline.

## 4F-K2 control

Keep K1 K2/M2/R0/T0. Use revised RelWithDebInfo `c5ad32904b17ab2d9149c918a2d474ede994395481302d4c95dd1603d090b0bc` for this study only. Matched Audi fixed clock runs reproduced 90/90 schedule signatures in each repeat and reverse pass. No production timing or contact promotion.

## 4F-K1 production reference

Profile K2 M2/R0/T0 with transactional inertia, explicit SDK boundary and one reference-frame normalisation. K0 supplies rollback. Compare History and Small separately, PodA2 36.160294 g with 227 torque events and 6Sequence38 end up 0.999919. These are reproducibility controls and include physical errors.

[4F-J2](../physics/MECHANICAL_TRAVEL.md) adds research references only. Preserve 21.1686 g A320 and 36.1603 g A380 production controls. Use Frozen.csv to separate common-state impulse from later trajectory divergence.

Resolve a stage in [history](CALIBRATION_HISTORY.md), locate the exact Full, Review or named variant in [inventory](ARCHIVE_INDEX.csv), then confirm executable and fixture identity. Use final or revised evidence identified by the local report. Draft, pre-followup, initial, smoke, sensitivity and failed attempts have diagnostic value only.

|Question|Reference and limitations|
|---|---|
|Aircraft forces|A320 gear and lateral, A380 clean Stage 2, later high lift 164722_274, gear, lateral, spoiler and six-surface suites. Compare actual deployment and linked controls before optional allocation.|
|Loading and support|AircraftMassCGInertiaCalibration and AircraftGroundPhysicsCalibration. Check revised outputs, parking logs and subsequent Harrier Stage 9 separately.|
|Airbus manual|FlyByWire, FBW refinement, runtime alpha fix, automatic trim and phase, flare and A380 flare refinement. Default Direct.|
|Automation|Stages 1, 2, 3, 3B, 3C and Stage 4. Stage 4 is the ordinary comparator. Preserve 3C switches and original withdrawal failures. 4B–D are opt-in trials only.|
|Measurement and contact|4E corrected reporting with Legacy feedback. 4F study Off, reference A for isolated comparison. 4F-B corrected runway, 4F-C original tyre with revised single-action braking protocol.|
|Other aircraft|SR22 Stage 2 and Harrier 1–9 including 8B. Use Stage 5 default reaction and separate optional assistance.|
|Shared systems|SharedAtmosphericWindCalibration, SharedVirtualWindTunnel, Stage 4 scripted avionics and 4F-C native round trip.|

Stage 4F-C baseline executable SHA-256 `5a0aafdd7c987364b4f62d0e72ba49a13ca9eea985d112fadd08110643af9fb4`. Its [comparison totals](REGRESSION_PROCEDURES.md) are archived results. Do not treat every legacy failure as an acceptance threshold. Do not use a Review subset as a complete numerical oracle.

## Stage 4F-A • 2026-12-31

Preserve assigned stops, legacy Airbus feedback, existing tyre model and limits. No experimental calibration was accepted. Original 4F-C executable SHA-256 5a0aafdd7c987364b4f62d0e72ba49a13ca9eea985d112fadd08110643af9fb4 remains the comparison image. Final investigation image SHA-256 78f662f8d8b595302a3230d7511b53499e450cc7352911c637a1fb776926488c passed 27 CTests. Use its default path for comparisons and R for extended structural observation. Neither successful completion nor reduced peak implies recovery.

## Stage 4F-D wheel results

Retain A, the historical single activation at 2 s and the original aircraft resolvers. The 4F-D image cbac0efcb9b87dca87d443038c839149e35461887eb56bc87df383cab5f4403c passed 28 CTests. New fixture results establish finite axle and single impulse accounting controls only. The pre-change comparison image 78f662f8d8b595302a3230d7511b53499e450cc7352911c637a1fb776926488c remains preserved locally as Accepted.exe in the 4F-D evidence directory.

## 4F-E references

Retain 4F-D production behaviour and all older calibration evidence. Accept only the isolated mathematical controls as additional references. With sufficient brakes the 15° Audi ideal holds and 16° slides. The settled 62,500 kg A320 5° cross-slope is an experimental comparison, not a replacement default. Use [handover](../SESSION_HANDOVER.md) for the verified image.

## 4F-L • reference scope

Retain the 4F-E production baseline for ordinary driving. Accept the ideal equations and selected demonstrations as regression fixtures only. No promotion of the experimental spring, spin or collision mechanics.

## 4F-D2 comparison controls

Retain the original 4F-L presets and historical G. Compare 4F-D2 Review CaseResults.csv, AdditionalCases.csv, LoopComparison.csv, ThresholdCheck.csv and Ordering.csv under the same schedules and inputs. The finite spin and disk checks are isolated references only. See [measured outcomes](../next-stage/STAGE_4F_D2_BRIEF.md).

## Integrated contact comparison controls

Retain 891579.13 N s net interval magnitude and 19448406.61 versus 1207164.57 N m s angular impulse magnitudes for the historical 350 t 60 Hz pod fixture. Preserve disabled ground, B7 and proving controls. Accept isolated impulse arithmetic only. See [4F-F](../physics/CONTACT_ARCHITECTURE.md).

## 4F-G • comparison references only

Use [handover](../SESSION_HANDOVER.md) for the executable and archive. B7 historical ring 95.974 m sampled path and −23.877 m at stop. B7 E2 with pressure dynamics and C0/C1 measured 96.747/103.702 m path and 15.483/0 locked wheel-seconds. E5 C1 measured 111.181 m path and −0.318 m at stop. Keep B0 and the 17-field reference. No tyre, controller or production change accepted.

## 4F-H reference fixtures

History I = diag(3,4,6), w = (0.7,1.3,−0.55) rad/s for 1500 leaves at 150 Hz. R0 adds 0.06059123337 J. R3 final attitude error about 6.81e−9 degrees. R4 free energy change about 5.86e−14 J. Regression anchors only. No production promotion.

## H2 repeatability anchors

R4, 150 Hz, 10 s, diag(.003,.004,.006). Legacy orientation error 155.334 degrees. M1/M2 about 0.009521 degrees. History R0 still gains 0.06059123 J. At 180 Hz a clipped 1e8 N m moment contributes 555555.56 kg m²/s before split restoration. Regression anchors only.


## Stage 4F-I update

Retain the H2-compatible M0/R0 reference, 180 Hz 61-second joint parking, normal and severe drops, the step discontinuity and the 65-second heavy takeoff ceiling. Fixed tick equivalence is limited to measured fixtures.

## Stage 4F-J review

Retain the Stage I production reference. The J platform and two-body checks establish isolated momentum and work controls only. Use the Verified directory for final runs and Trajectories.source to identify earlier single-rate sensitivity evidence. A comparison baseline is not a handling endorsement.
