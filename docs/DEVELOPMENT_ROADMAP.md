# Development order

## Stage 4G-C2 • 2027-01-02

4H presentation and Audi judder can proceed independently, then 4F-K3B contact and energy closure. Keep Stage 5 ILS behind validated approach and recovery gates. No new aerodynamic stage scheduled. Preserve SDK-M1 and diagnostic-only SDK-M2. See [equilibrium and laboratory guide](physics/GEOMETRY_C2.md).

## Stage 4G-C • 2027-01-02

Review [geometry and wind tunnel](physics/GEOMETRY_STUDY.md). Production remains K2/M2, simulator inversion, R0/T0/F0, Direct and manual engagement with existing guards. No offsets promoted. SDK-M1 retained, SDK-M2 diagnostic only. Keep 4H and K3B in sequence. Before ILS validate clean and high-lift zero lift and tail balance against independent references. Revisit controller tuning only with confirmed equilibria.


## Stage 4G-B • 2027-01-02

[4G-B investigation](systems/LONGITUDINAL_RECOVERY.md) completed with production promotion withheld. Next review [4G-C](next-stage/STAGE_4G_C_BRIEF.md) for the original A320, A380 and SR22 geometry. Keep 4H presentation stalls and Audi judder, then 4F-K3B contact transitions before Stage 5. Keep SDK-M2 diagnostic only. All established programmes below remain scheduled.


## Stage 4G experimental review

4G feedback reviewed experimentally → [4G-B sustained recovery](next-stage/STAGE_4G_B_BRIEF.md) → [4G-C geometry and pitch](next-stage/STAGE_4G_C_BRIEF.md) → 4H rendering and presentation → [4F-K3B mechanical contact transitions, rank-aware constraints and MAX_FORCE retirement](next-stage/STAGE_4F_K3B_BRIEF.md) → 5 ILS → 5B thrust reversers → 5C anti-skid and autobraking → 6 autoland. Schedule K3B provisionally after 4H. Require it for contact-dependent landing and automatic landing validation. SDK-M1 complete. [SDK-M2](next-stage/SDK_M2_BRIEF.md) remains a separate diagnostic proposal without a confirmed application failure.

## 4F-K3A experimental review

[Mechanical findings](physics/CONTACT_ARCHITECTURE.md). Separate airborne [4G](next-stage/STAGE_4G_BRIEF.md) from contact-dependent landing work. Preserve 4G-B, then 4G-C geometry, wind tunnel and pitch investigation before ILS, 4H presentation including remaining Audi judder, 5 ILS, 5B reversers, 5C anti-skid/autobrake and 6 autoland. All other approved programmes remain scheduled as below. SDK-M1 complete. [SDK-M2](next-stage/SDK_M2_BRIEF.md) is a separate diagnostic proposal only.

## SDK-M1 review

[Shared inverse audit](next-stage/SDK_M1_BRIEF.md) completed and published as `21df28312e653a528f9aac5ddda1678b914eb5f9`. FlightSimulator adopted this revision. Next targeted mechanics is [K3A](next-stage/STAGE_4F_K3A_BRIEF.md). GLM-M1 remains separate.

## Stage 4F-K3 review

[K3](physics/CONTACT_ARCHITECTURE.md) completed as an experiment. Before contact promotion require [K3A](next-stage/STAGE_4F_K3A_BRIEF.md), a targeted deformation and convergence correction. Keep SDK-M1 separate before 4G. Preserve the remaining camera, lighting, GLM-M1, 4G-B, 4G-C and gameplay programmes.

## 4F-K2 review and future ownership

Retain K1 M2/R0/T0 pending review of the [clock experiments](physics/SUSPENSION_TIMING.md). Next review [4F-K3](next-stage/STAGE_4F_K3_BRIEF.md), then [SDK-M1](next-stage/SDK_M1_BRIEF.md) immediately after the K integration series, before 4G. Preserve 4G corrected Airbus physical feedback, 4G-B sustained recovery and 4G-C pitch attitude and nose-first arrival before 4H presentation performance, 5 ILS, 5B thrust reversers and 6 automatic landing. Retain the later validation, calibration, distribution and gameplay programmes below.

Three independent proposed programmes now have dedicated briefs.

* [Global camera management](next-stage/GLOBAL_CAMERA_BRIEF.md) separates persistent preferences, attachment geometry, interpolation and camera cuts across replay and live challenges.
* [Vehicle lights and ground illumination](next-stage/VEHICLE_LIGHTING_BRIEF.md) covers Audi, Harrier and SR22 using the existing controls and Airbus lighting review.
* [GLM-M1](next-stage/GLM_M1_BRIEF.md) addresses remaining simulator-owned mathematics with per-subsystem validation, precision boundaries and rollback. Keep the shared SDK task separate.

Completed investigations include aerodynamic and ground calibration, Airbus FBW and automation through Stage 4, experimental 4B–D, measurement audit 4E, structural audit 4F, circular surface corrections 4F-B and tyre investigation 4F-C. Harrier reached Stage 9 and SR22 Stage 2. See [history](calibration/CALIBRATION_HISTORY.md) and [open defects](KNOWN_ISSUES.md).

[4F-A](next-stage/STAGE_4F_A_BRIEF.md) completed an experimental comparison. The coupled stop correction is still open. [4F-D](next-stage/STAGE_4F_D_BRIEF.md) is an isolated wheel investigation with no production promotion. Require a joint structural and wheel regression before adopting any new tyre path. Static support was investigated independently. 4F-D2 found unresolved reverse and banked stability limits. Carry these into joint contact and reserve a separate brake proportioning and slip control investigation before production. Migrate verified feedback before recovery tuning. Defer ILS until core physics and recovery validation. The following programme is a planning record supplied by the owner.

### Phase 1 — Remaining core physics

| Stage | Development |
|---|---|
| 4F-A | Investigation completed. Structural integration remains unresolved. |
| 4F-D | Experimental investigation complete. Finite brake torque, wheel inertia and passive tyre solver |
| 4F-E | [Static support investigation](next-stage/STAGE_4F_E_BRIEF.md) complete. Experimental only |
| 4F-L | [Vehicle proving ground](gameplay/VEHICLE_PROVING_GROUND.md) • optional recovered loop and jump experiments |
| 4F-D2 | [Brake distribution, wheel locking and directional stability](next-stage/STAGE_4F_D2_BRIEF.md) • research completed, production unchanged |
| 4F-F | [Integrated compliant suspension and structural contact](next-stage/STAGE_4F_F_BRIEF.md) • experimental results, integration open |
| 4F-G | [Brake distribution and ABS](next-stage/STAGE_4F_G_BRIEF.md) • experimental, promotion blocked |
| 4F-H | [Direct rotational integration audit](next-stage/STAGE_4F_H_BRIEF.md) |
| 4F-I | [Suspension and fixed-step investigation completed](physics/SUSPENSION_TIMING.md). Experimental only. |
| 4F-J | [Aircraft structure and moving supports](next-stage/STAGE_4F_J_BRIEF.md) • investigated, promotion blocked |
| 4F-J2 | [Mechanical travel and structural load transfer](physics/MECHANICAL_TRAVEL.md) investigated. Dynamic integration blocked. |
| 4F-K1 | [Production mathematics and rotation](next-stage/STAGE_4F_K_BRIEF.md) • K2 profile, M2/R0/T0, smooth R3 deferred |
| 4F-K2 | [Fixed timestep, interpolation, spring integration and parking](next-stage/STAGE_4F_K2_BRIEF.md) |
| 4F-K3 | [Mechanical-stop convergence, tyre and structural compliance, collision load transfer and MAX_FORCE removal](next-stage/STAGE_4F_K3_BRIEF.md) |
| SDK-M1 | [Matrix inversion correction and dependency audit](next-stage/SDK_M1_BRIEF.md) completed and published |
| 4F-K3A | [Post-bottoming deformation, identical impacts, convergence, energy closure, SR22 and Harrier equilibrium and conditional limiter retirement](next-stage/STAGE_4F_K3A_BRIEF.md) |
| 4G | Corrected Airbus Normal Law feedback migration |
| 4G-B | Sustained longitudinal recovery and protection |
| 4G-C | [Aircraft longitudinal geometry, equilibrium and touchdown C1–C4](next-stage/STAGE_4G_C_BRIEF.md) for A320, A380 and SR22. Required before ILS. |
| 4H | Rendering performance, presentation stalls and remaining Audi judder |
| SDK-M2 | [Shared Matrix4x4 inversion and consumer compatibility](next-stage/SDK_M2_BRIEF.md), provisionally after 4H and before Stage 5, subject to review |

The stage numbering reflects the historical investigation order. Preserve these identifiers even though Stage 4F-A is scheduled after Stage 4F-C.

### Pre-release milestone

Complete the [commercial licensing and distribution audit](next-stage/COMMERCIAL_RELEASE_AUDIT.md) before commercial release. Require a third-party register, automated packaging and licence-notice checks.

### Worldwide terrain track

**W0 complete.** The [local inventory](ASSET_LOCATIONS.md) covers 36.02 GB, including 14,049 archived HGT addresses, coarse DEMs, imagery, vegetation and land classification. Rights, voids, precision and polar coverage remain separate concerns. Preserve the audit in build/terrain-audit/20261231_201839_569.

**W1 proposed.** Verify possible column −1 access for leading voids in HeightTerrainData::interpolateZ and possible 1199 versus 1200 interval mismatch in ScaledHeightTerrainData::Load. Test edges, signed coordinates, datums, normals and clearance on independent controls before importing any worldwide terrain. Keep 4F-E analytical fixtures independent of the loader.

### Phase 2 — Airbus automation

| Stage | Development |
|---|---|
| 5 | ILS localiser and glideslope capture |
| 5B | A320 and A380 thrust reversers |
| 5C | Proposed aircraft anti-skid and autobraking |
| 6 | Automatic landing, flare and rollout |
| 7 | Integrated flight validation |
| GC1–GC3 | [First playable challenges](gameplay/FLIGHT_CHALLENGES.md) with reproducible scenery, scoring and replay |
| 8 | Final Airbus handling and performance calibration |

The approved challenge programme runs from [GC1 to GC13](gameplay/FLIGHT_CHALLENGES.md). See the [scoring proposal](gameplay/CHALLENGE_SCORING.md), [racing and low-level missions](gameplay/AIR_RACING.md) and [Harrier carrier programme](gameplay/CARRIER_OPERATIONS.md). Prioritise GC1–GC3 after integrated flight validation. Preserve the separate final Airbus calibration.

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

### Meridian Gate • AR1–AR10

[Original air racing championship](gameplay/AIR_RACING_CHAMPIONSHIP.md) develops GC9 through aircraft, gates, timing, smoke, ghosts, broadcast, seasons, asynchronous racing, venues and live multiplayer. Independent future scope alongside carrier, proving-ground and Formula plans.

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

## Contact dependencies after 4F-F

Retain carrier and Harrier vertical landing support, AW109 gear and elevated hospital helipad contact, tow truck, towbar and pushback reactions, Formula and proving-ground load transfer, inclined and elevated extreme-airport runways and aerobatic air racing. These need reliable contact identity, momentum exchange and replay, with moving support and clearance where applicable. Future work follows [4F-G](next-stage/STAGE_4F_G_BRIEF.md), gated [4G](next-stage/STAGE_4G_BRIEF.md), [4G-B](next-stage/STAGE_4G_B_BRIEF.md), pitch calibration 4G-C, [4H](next-stage/STAGE_4H_BRIEF.md) and [5](next-stage/STAGE_5_BRIEF.md).

## Braking dependencies after 4F-G

Keep [4F-H](next-stage/STAGE_4F_H_BRIEF.md), [4F-I](next-stage/STAGE_4F_I_BRIEF.md) and [4F-J](next-stage/STAGE_4F_J_BRIEF.md) distinct from Airbus feedback 4G, sustained recovery 4G-B, pitch calibration 4G-C, performance 4H, ILS 5, reversers 5B, autoland 6, integrated validation and final handling. Preserve all gameplay programmes.

Future Audi yaw stability research is justified by split-grip departure. First establish measured combined slip, speed observer validity, separate yaw target and actuator bounds. No hidden yaw control in ABS. Aircraft anti-skid needs per-gear speed sensing, touchdown inhibition, spin-up and brake thermal limits. Autobrake and rejected takeoff require deceleration feedback, armed/disarm logic, pilot override, wheel availability, spoilers, reverse thrust and landing validation. Preserve SR22 differential input and Harrier outrigger and moving support limits. No aircraft use of Audi thresholds.

## 4F-H results and subsequent dependencies

4F-H research completed with production migration deferred. Keep R0 as the common reference in [4F-I](next-stage/STAGE_4F_I_BRIEF.md) suspension energetics, then [4F-J](next-stage/STAGE_4F_J_BRIEF.md) structural impacts. Preserve 4G physical feedback, 4G-B recovery, 4G-C attitude calibration, 4H performance, 5 ILS, 5B thrust reversers and 6 automatic landing in that order.

Keep separate work for dynamic tyres, ABS recalibration, explicit ESC, aircraft anti-skid and autobrake. Propeller and rotor angular momentum must be accounted for separately before modelling SR22 gyroscopic response, slipstream and P-factor or helicopter dynamics. Recheck moving supports for carriers and high-rate convergence for Formula and aerobatic racing. These are dependencies only.

## 4F-H2 handoff and clipping removal

Retain M0/R0 for explicit rollback from [K1 mathematics](physics/PHYSICS_MATHEMATICS.md). The [4F-I](next-stage/STAGE_4F_I_BRIEF.md) investigation covered fixed steps. [4F-J](next-stage/STAGE_4F_J_BRIEF.md) investigated coupled structural impulse, moving supports, overlapping geometry, severe landing and whole-vehicle energy. Eliminate physically unjustified force, moment and rate clipping only after stable integration, compliant suspension and coupled impacts are demonstrated. Retain corruption guards. Following SDK-M1 and K3A, continue with 4G Airbus load feedback, 4G-B sustained recovery, 4G-C attitude calibration, 4H performance, provisional SDK-M2 and 5 ILS. All gameplay and longer-term plans stand.

### K3 Audi presentation addendum

Stage 4H should follow the Audi K3 frame audit with repeated complete ring laps, camera-relative screen positions, shadow atlas movement, Qt dispatch, streaming, capture and compositor timing.
