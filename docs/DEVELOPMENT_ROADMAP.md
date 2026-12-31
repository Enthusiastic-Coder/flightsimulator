# Development order

Completed investigations include aerodynamic and ground calibration, Airbus FBW and automation through Stage 4, experimental 4B–D, measurement audit 4E, structural audit 4F, circular surface corrections 4F-B and tyre investigation 4F-C. Harrier reached Stage 9 and SR22 Stage 2. See [history](calibration/CALIBRATION_HISTORY.md) and [open defects](KNOWN_ISSUES.md).

**Next is [4F-A](next-stage/STAGE_4F_A_BRIEF.md)**, pending a separate implementation request. Investigate structural coupling before adopting any new tyre path. Resolve brake dynamics before static support. Migrate verified feedback before recovery tuning. Defer ILS until core physics and recovery validation. The following programme is a planning record supplied by the owner.

### Phase 1 — Remaining core physics

| Stage | Development |
|---|---|
| 4F-A | Coupled structural impulses, effective mass, angular response and energy |
| 4F-D | Finite brake torque, wheel inertia and passive tyre solver |
| 4F-E | Static friction, parking stability and inclined ground |
| 4G | Corrected Airbus Normal Law feedback migration |
| 4G-B | Sustained longitudinal recovery and protection |
| 4H | Rendering performance and intermittent presentation stalls |

The stage numbering reflects the historical investigation order. Preserve these identifiers even though Stage 4F-A is scheduled after Stage 4F-C.

### Phase 2 — Airbus automation

| Stage | Development |
|---|---|
| 5 | ILS localiser and glideslope capture |
| 5B | A320 and A380 thrust reversers |
| 6 | Automatic landing, flare and rollout |
| 7 | Integrated flight validation |
| 8 | Final Airbus handling and performance calibration |

### Phase 3 — Other aircraft

- SR22 Stage 3 propeller slipstream, P-factor, tail interaction and gyroscopic effects.
- SR22 dedicated cockpit and instrumentation.
- Dedicated Harrier cockpit.
- Harrier nozzle-angle controls and indications.
- Harrier transition dynamics refinement.
- Helicopter import from ADS-B Flight Tracker. Evaluate the [AW109](ASSET_LOCATIONS.md) alongside the EC135 after reviewing asset licences and commercial redistribution rights.
- Air ambulance flight dynamics.
- Collective, cyclic, anti-torque and rotor dynamics.
- Royal London Hospital rooftop helipad at Whitechapel.
- Helicopter missions and future carrier operations.

### Phase 4 — Worldwide environment

- Worldwide elevation data and terrain streaming.
- Worldwide aviation database integration.
- Commercial-use licensing audit.
- Airport and runway import.
- Navigation aids.
- VOR, NDB, ILS and waypoint data.
- Airbus ND range selection.
- Nearby airport and navigation-symbol display.
- Flight planning and waypoint navigation.

### Phase 5 — Ground operations and visual realism

- Tow truck and towbar.
- Aircraft pushback.
- Steering and towing articulation.
- Touchdown tyre smoke.
- Persistent runway rubber marks.
- High-altitude condensation trails.
- Global camera controller.
- Realistic handheld camera motion.
- Circular runway experimental aircraft operations.
- Aircraft carrier operations.
- Physical joystick validation.
- Wind-tunnel visualisation improvements.
- Further rendering optimisation.

### Phase 6 — Future Formula racing simulator

A future separate racing application may reuse the validated shared physics and rendering capabilities.

| Stage | Development |
|---|---|
| R1 | Audi vehicle dynamics validation |
| R2 | Advanced tyres, slip, temperature and wear |
| R3 | Suspension geometry and anti-roll bars |
| R4 | Engine, gearbox and differential |
| R5 | Original Formula single-seater |
| R6 | Aerodynamic downforce and ground effect |
| R7 | Racing circuits, Folkestone scenery and kerbs |
| R8 | Computer-controlled racing opponents |
| R9 | Practice, qualifying, races and telemetry |
| R10 | Multiplayer and commercial preparation |
