# Flight challenge programme

Approved planning scope. No challenges or scenery ship with Stage 4F-D. Follow the [engineering order](../DEVELOPMENT_ROADMAP.md) and [asset review](../ASSET_LOCATIONS.md).

| Stage | Development |
|---|---|
| GC1 | Shared scenario and challenge framework |
| GC2 | Physics-based scoring and flight debrief |
| GC3 | Gibraltar and Heathrow landing challenges |
| GC4 | Historical Kai Tak airport |
| GC5 | Madeira and terrain-dependent turbulence |
| GC6 | Paro Himalayan valley approach |
| GC7 | Lukla and mountain airstrips |
| GC8 | Low-level river and valley flying |
| GC9 | [Aerobatic air racing AR1–AR10](AIR_RACING_CHAMPIONSHIP.md) |
| GC10 | Harrier aircraft-carrier challenges |
| GC11 | London air ambulance rescue missions |
| GC12 | Personal records, achievements and ghost replay |
| GC13 | Online leaderboards and competitive challenges |

## Scenario contract

Use a versioned data definition, potentially JSON, resolved against existing world, vehicle, airport and atmosphere systems. Include aircraft, initial position and attitude with declared frames, airspeed, fuel, payload and configuration. Pin the airport layout and terrain revision, time of day, weather, wind and turbulence seeds. Define ordered checkpoints, objectives, failure rules, permitted assistance and the version of the [scoring rules](CHALLENGE_SCORING.md).

Store a replay and event evidence with the resolved scenario and software versions. Compare personal records and [race ghosts](AIR_RACING.md) only within compatible classes. Online competition needs reproducible verification and an explicit sharing action. Validate [moving deck challenges](CARRIER_OPERATIONS.md) against deck-relative data.

## Destination studies

| Destination | Challenge |
|---|---|
| Kai Tak, Hong Kong | Historical checkerboard Runway 13 approach |
| Madeira | Coastal approach, crosswinds and terrain-induced turbulence |
| Paro, Bhutan | Himalayan mountain valley navigation |
| Lukla, Nepal | Short uphill STOL runway |
| Gibraltar | Rock-induced turbulence |
| Courchevel | Alpine inclined runway |
| Saba | Short cliffside runway |
| St Maarten | Low approach over Maho Beach |
| Innsbruck | Mountain valley approach |
| London City | Steep urban approach |
| Skiathos | Short coastal runway |
| Porto Santo | Island weather and approach |

Start with existing Heathrow and Gibraltar assets. Investigate real runway position, both thresholds, elevations and longitudinal gradients, terrain resolution and collision, historical layouts, landmarks, obstacles, lighting, navigation aids and weather. Record licences for each data source and redistribution rights for every asset. Establish aircraft suitability before enabling a destination. Evaluate a dedicated STOL aircraft for Lukla and remote strips.

## Shared atmosphere

Extend the existing atmosphere with mountain waves, orographic lift, leeward turbulence, terrain downdrafts, wind shear, rotors, valley winds, coastal turbulence and justified building wakes. Record the seed, spatial model and terrain version. Reproduce the wind field independently of rendering rate.

## London rescue

Evaluate the AW109 for air ambulance missions at the Royal London Hospital rooftop helipad, Whitechapel. Require validated rotor dynamics, urban obstacles, approach clearance, departure planning, landing precision and safe abort credit before adding timed objectives. Preserve other helicopter candidates and shipboard missions.
