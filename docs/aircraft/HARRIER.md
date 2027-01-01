# Harrier development ledger

Use HarrierRigidBody.cpp and the Harrier headers in the [source map](../SOURCE_CODE_MAP.md). Chronology and evidence reside in [history](../calibration/CALIBRATION_HISTORY.md). Avoid applying Airbus control assumptions.

|Stage|Mechanism and preservation test|
|---|---|
|1|Dissipative profile drag removes the singular response. Sweep through zero lift and inspect drag work.|
|2|Conventional wing and tail response. Reproduce polars and longitudinal trim.|
|3|Aileron and rudder hinge fixes. Check lateral signs and all six equilibrium residuals. The historical 80.263 m/s approach limitation remains a comparator.|
|4|Four main nozzles share actual 0–100° travel with 70°/s slew. Resolve thrust direction from actual angle through deployment and reversal.|
|5|Default reaction path. Actual nozzle and air-relative speed schedule bleed authority. Subtract allocated bleed from the common engine budget before distributing remaining main thrust. Inspect each r×F.|
|6|Optional rate damping, attitude capture and reserve management. Saturation cannot create thrust.|
|7|Vertical speed, altitude, horizontal drift and position hold, landing assistance and touchdown latch. Verify ground inhibition and cancellation.|
|8|Optional per-axis aerodynamic and reaction blending. Compare requested and delivered moments under manual thrust and nozzle changes.|
|8B|Release the outer hover reference on handover to inner attitude hold. All 16 original launches missed equilibrium tolerances. Historical outcomes included 28 completed, 32 attitude or rate guards and four ground buffers.|
|9|Shared terrain-relative tyres, progressive unilateral suspension stop, parking changes and optional ground effect. Check ground reactions separately from airborne lift.|

At 8000 kg, 300 m, 90° nozzles the 120 s Stage 7 hover ended about .267 m from target with .060 m peak height error. The .50 m/s descent gave about .392 m/s first contact. At 8800 kg and 3000 m full thrust could not maintain altitude. Earlier stress peaks near 602 and 1153 kN involved chassis bottoming. Stage 9 is the contact reference. Ground-effect approximations do not establish reliable behaviour over arbitrary moving decks or slopes. Underside support corrupts some banked tyre comparisons.

A smooth handover does not demonstrate full forward-to-hover or hover-to-forward flight. Both remain unvalidated. Keep reaction controls and atmospheric gates intact. Dedicated cockpit, improved nozzle selection and commanded versus actual angle indication and transition refinement remain planned.

## Stage 4F-D wheel results

Four spin groups including outriggers. Retain quarter-lump disc estimates and existing brake allocation. Isolated checks at 8000 and 8800 kg. Exclude underside reaction from tyre work. See [carrier planning](../gameplay/CARRIER_OPERATIONS.md). The isolated fixtures prescribe load and speed and exercise the existing tyre resolver. They are not complete flight trials. See [handover](../SESSION_HANDOVER.md).

## 4F-E parking evidence

Retain Stage 9. Rear body and tail reactions affect integrated parking. A separate 8 t wheel-only support calculation with prescribed load transfer follows ±1.2 m/s² deck acceleration. This does not validate live deck velocity, heave or support geometry. See [handover](../SESSION_HANDOVER.md).

## Integrated stage regression

The 60 Hz Stage7 Land050 row in the Stage 9 rerun peaks at 31031 N. Keep the structural paths and outrigger loads separate. Prescribed deck tests do not validate complete moving-deck landings.
