# Harrier carrier programme

Future [GC10](FLIGHT_CHALLENGES.md) requires a moving-support audit and [4F-F](../next-stage/STAGE_4F_F_BRIEF.md) evidence.

| Stage | Development |
|---|---|
| HC1 | Aircraft-carrier geometry and collision audit |
| HC2 | Moving-deck contact physics |
| HC3 | Wave-driven carrier motion |
| HC4 | Harrier transition and hover refinement |
| HC5 | Carrier-relative cockpit instruments |
| HC6 | Jet–deck aerodynamic interaction |
| HC7 | Vertical landing and takeoff challenges |
| HC8 | Ski-jump takeoff |
| HC9 | Night and adverse-weather challenges |
| HC10 | Scoring, cinematic replay and leaderboards |

Use surge, sway, heave, roll, pitch and yaw. Resolve the touchdown location in deck coordinates. At world arm r from the carrier reference point use v_deck = v_carrier + ω_carrier × r. Subtract this from aircraft point velocity. Verify provider sign, reference point, interpolation and deck work for both tyres and structural stops before introducing hover assistance.

Plan wave-driven ocean motion, wind over deck, island turbulence, jet exhaust interaction, deck-relative hover cues, deck lighting, markings, moving targets, spectator cameras and helicopter shipboard operations. Establish daylight stationary-deck controls before adding waves, night and adverse weather.

## Proposed scoring

Use deck-relative attitude and velocities at the instant of contact. Apply the same [evidence requirements](CHALLENGE_SCORING.md) used for runway challenges.

| Measurement | Points |
|---|---:|
| Landing position | 250 |
| Relative touchdown velocity | 200 |
| Horizontal drift | 150 |
| Attitude relative to deck | 150 |
| Gear loading | 100 |
| Fuel efficiency | 50 |
| Completion time | 100 |
| **Total** | **1,000** |
