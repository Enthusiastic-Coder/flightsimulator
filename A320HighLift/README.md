# A320 high-lift calibration — review package

19 December 2026. Prepared from the supplied BAA320.zip and AeroControlSurface.zip. **Not yet a FlightSimulator patch.** The independent C++17 reference calculation is tested, not a validated flight model.

## Findings
- a320.afl has 721 samples; CL at zero degrees 0.25, linear slope 0.162/degree, maximum 2.032 at 11 degrees. The approximate existing finite-wing-only peak is 1.863 at zero Mach (AR 9.557, efficiency .745). The file is a section curve, not a measured whole-aircraft curve.
- Projected X/Z area of the four wing section quadrilaterals is 123.2439 m², span approximately 34.32 m, vs published A320 reference area 122.4 m². This is geometric projected area, not the exact sum of trimmed subelements used by the solver. The wing geometry should be retained.
- No slat geometry is defined in the body file. Four trailing-edge flap controls exist. The left inner flap translation parameters are 0.30/30; right inner 0.35/30; preserve until visual/physics calibration.
- airFlapIncr reads an already scaled target and compares against unscaled values; use a discrete configuration state independent of the physical deflection. F1/F2 should clamp at five lever detents 0,1,2,3,4 (FULL); CONF 1 and 1+F are two variants of detent 1, not six independent lever detents.
- AeroControlSurface currently applies 1 + deflection/10 to CL and CD on flap-referenced subelements. A replacement high-lift model should disable this multiplier only on A320 wings. Never stack it with the new model.
- Existing AirProperties::Airspeed maps true to indicated/equivalent velocity via density ratio. AeroSectionSubElementForceGenerator subsequently multiplies the square of this velocity by local density, apparently applying density reduction twice, and uses this velocity for Mach. Audit units and fix separately with regression tests; this affects all aircraft, especially cruise. Do not roll this into the flap change silently.

## Reference model
A320HighLiftReference.h: six low-speed whole-aircraft target curves. CLmax (0,1,1+F,2,FULL) and attached-flow drag-polar parameters are chosen from a published A320 performance model; CONF 3 CLmax and drag values are interpolated/estimated. Zero-lift angles, stall angles, shoulder and negative/post-stall behaviour are engineering assumptions, not Airbus measured data. CD is a total-aircraft reference, not a section CD. The illustrative separated-flow drag branch is not calibrated. No new CM target is invented here.

Sources:
- EASA A.064 issue 12, p.24, flap/slat geometry: https://www.easa.europa.eu/sites/default/files/dfu/EASA-TCDS-A.064_AIRBUS_A318%2C_A319%2C_A320%2C_A321_Single_Aisle-12-12092013.pdf
- Framework for Aircraft Trajectory Planning Toward an Efficient Air Traffic Management, Table 1: https://e-archivo.uc3m.es/bitstreams/46c8a444-c6ee-4120-9adb-5f2bf773a606/download
- Delisle and Takahashi, AIAA 2018-3502: https://labs.engineering.asu.edu/aircraft-design/sites/g/files/litvpz6121/files/2023/03/Takahashi_delisle_UnstableTakeoff_AIAA2018-3502.pdf
- Airbus A320 AFM GEN-VIEW 2/6, reference area 122.4 m²: https://crewserver1.piac.com.pk/Documents/Manual/A320/A320.AFM.with.supplement.pdf

## Integration plan
1. Add A320-only high-lift selection with discrete requested lever and continuous actual aerodynamic configuration; retain hydraulic actuator deflection separate from physical flap angle if legacy geometry uses scaled units. Initially explicit 1+F at detent 1 is reasonable if clearly labelled; add real slat-only mode logic as a separate step. Synchronize actual slats and flaps to their recorded state if replay is extended, with version compatibility. No change to A380, Harrier, carrier, or SDK.
2. Instrument a stationary wind-tunnel test of the actual force tree: zero angular rates, no wind, low Mach, known density, evaluate net forces over body AoA. Record wing-only and total CL/CD/Cm, actual area, and reference dynamic pressure. Existing section incidence, rotated normals, subelement areas, finite-wing corrections, induced drag, tail and body forces mean the aggregate result differs from a simple AFL lookup.
3. Fit A320-only sectional adjustments against aggregate target curves. Keep clean cruise behaviour as its own regression target; introduce explicit Mach dependence or blend to original clean model at higher Mach only after tests. Vary flap influence spanwise and slat effects across leading-edge regions. Use actual rather than commanded positions. Preserve local velocities, moment arms, downwash, geometry, and force application. Do not feed this total-aircraft CL/CD directly into every section; in particular do not add total-aircraft induced drag to the solver's own induced drag term. Retain existing CM pending quantitative pitch/trim tests.
4. Validate against target stall CL, approach trim, flap transition smoothness, left/right symmetry, zero-speed robustness, and current clean cruise tests. Evaluate mass/fuel separately; original constructor sets 42,800 kg, near empty. No mass change in this package.
5. Rendering: A320 exterior does not have separately animated flap meshes per earlier integration; need appropriate mesh groups before visually representing motion. Don't claim flap visuals from coefficient changes alone.

## Files and reproducible test
- A320_existing_curve.csv: exact AFL rows and approximate corrected CL (not a full force-tree output).
- A320_reference_curves.csv: modeled CL/CD at quarter-degree increments.
- A320HighLiftReference.h: standalone analytical reference evaluator.
- test_reference.cpp: compiler-independent smoke test and CSV generator.

    g++ -std=c++17 -Wall -Wextra -Werror test_reference.cpp -o test_reference
    ./test_reference > A320_reference_curves.csv

Test checks exact zero-lift and peak, post-stall reduction, finite/nonnegative drag, bounded CL, interpolation, and non-finite progress handling. It does not compile the Windows application or validate flight handling. No production files are changed.
