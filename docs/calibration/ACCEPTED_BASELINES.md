# Baseline selection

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

Latest baseline executable SHA-256 `5a0aafdd7c987364b4f62d0e72ba49a13ca9eea985d112fadd08110643af9fb4`. Its [comparison totals](REGRESSION_PROCEDURES.md) are archived results. Do not treat every legacy failure as an acceptance threshold. Do not use a Review subset as a complete numerical oracle.
