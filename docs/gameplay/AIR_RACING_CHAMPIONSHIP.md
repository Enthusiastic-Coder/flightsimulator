# Meridian Gate Championship • AR1–AR10

Design roadmap only. This is the dedicated line of work behind [GC9](FLIGHT_CHALLENGES.md). It preserves GC1–GC13 and the [other flying challenges](AIR_RACING.md). The [international series](https://airracex.com/) and its [official format](https://airracex.com/race-format/) inspired the idea of geographically separated pilots competing through precision flying. The simulator uses original aircraft, marks, routes, presentation, competition and scoring. Meridian Gate and M-7 are working names subject to clearance before release.

The visual identity uses an offset pair of meridian lines, a midnight-blue upper fuselage and a white underside with one amber wingtip stripe. A pilot can read bank direction from a chase camera. Gate silhouettes, numbers and audio cues supplement colour. All limits below are proposed game rules. Validate them in the simulator before freezing a course version.

## AR1 • M-7 racing aircraft

Develop a lightweight single-seat piston aerobatic aircraft with a dedicated cockpit, high roll authority, inverted fuel and oil support and calibrated positive and negative envelopes. The Edge 540 and Extra 330 suggest the performance class. Derive the M-7 mass, CG envelope, tensors, propeller and aerodynamic tables independently. Test power-on slipstream, P-factor, gyroscopic moments, control reversal, energy loss in sustained turns and stall recovery in upright and inverted attitudes. Record pilot exposure over time separately from structural peak loads. Require validated engine, propeller, stall and recovery behaviour before competitive use.

## AR2 • Pylons and 3D editor

Store a reusable versioned course file with geodetic datum, local gate frames, pylon dimensions, obstacle clearance, permitted directions, sector boundaries and start and finish volumes. Configure inflatable pylons, horizontal pairs, left and right knife-edge gates, slalom elements and vertical reversals. Render the required exit attitude and a go-around corridor during editing. Validate terrain, buildings, span clearance, recovery height and feasible gate-to-gate energy. Let users save drafts offline. Any geometry or rule edit gives a new competition hash.

## AR3 • Judging

Sweep the aircraft reference point through each oriented gate plane. Find the earliest forward crossing within the physics step, interpolate time and attitude there, and sweep the wing and tail volumes against both pylons. Reject reverse crossings, duplicates, skipped gates, out-of-height crossings and clock discontinuities. Record sector and lap times from simulation time. Replaying at a different render FPS must yield identical decisions.

Proposed tolerance is ±10° about wings-level or the prescribed ±90° knife-edge. Add 1.5 seconds for an attitude miss within a further 10°, invalidate beyond it. Add three seconds per distinct inflatable strike with one event per continuous contact. Exceeding the published soft pilot load for over 0.25 s adds two seconds per excursion. A hard structural or pilot limit invalidates the run. Missing a gate, collision with scenery, reset or departure from the published volume also invalidates. Store every reason and raw time for debrief. No finishing points on invalid flights.

## AR4 • Smoke and instruments

Give the pilot switchable smoke, an exposure G-meter, sector clocks, live deltas, course direction and next-gate cues with immediate penalty notices. Advect smoke in the sampled atmospheric wind, bound its lifetime and separate it from the physical flow. Wake interaction requires future approval. Share the wind field and visualisation infrastructure with aerodynamic flow tools. Test that smoke quality changes leave flight hashes unchanged.

## AR5 • Ghosts and telemetry

Compare a personal best, previous run or downloaded competitor. Use time-indexed positions and shortest-arc quaternion interpolation. Ghosts cannot apply forces or trigger gates. Compare tracks, altitude, speed, load, specific mechanical energy and time gained per gate. Provide elapsed-time and gate-relative alignment. Preserve course, rules, flight model, inputs, initial state, aircraft configuration, weather seeds and integrator metadata with each recording. Use sidecars where historical BIN versions lack fields.

## AR6 • Broadcast

Reuse the global camera, recorder and export systems. Direct automatic trackside and telephoto-style tracking shots, chase, cockpit, start and finish cuts from predicted crossings. Show split-screen ghosts, smoke, ranking and sector graphics in slow-motion replay. Export MP4 in landscape and vertical framing with safe graphic margins. Test occlusion, continuity across seeks and agreement between burned-in and scored times.

## AR7 • Championship

Practice is unlimited. Training mode can slow time and show recovery routes. Separate assists and difficulty classes from ranked records. Each meeting pairs two original layouts, Sprint and Climb. Qualifying takes the median corrected time of three valid Sprint attempts within five starts. Eight qualify for seeded head-to-head ghost knockouts. Each duel sums one Sprint and one Climb. Lower valid combined time advances. Resolve ties by fewer penalties, then qualifying order. If both invalidate, allow one rerun then use qualifying order. Rank eliminated pilots by round and valid duel time.

Proposed points are 16, 12, 9, 7, 5, 4, 3 and 2. Add one point for two penalty-free final runs. Count the best five of six meetings, then wins and lowest total penalty time. Keep personal records by aircraft and course revision. Test ties, withdrawals, no valid qualifiers and version changes.

## AR8 • Asynchronous competition

Publish standardised course and aircraft manifests, fuel, weather, deterministic wind and turbulence seeds, assistance policy, integrator and flight-model identifiers. Players anywhere can practise offline and later submit a recording and input stream. Check integrity, course hash and engine version, reject gaps, unsupported clocks, impossible states and invalid metadata. Re-simulate authoritatively before leaderboard publication. Separate provisional scores, rejections and appeal records. Distribute consented, validated replays with privacy controls. No live connection is needed during an attempt.

## AR9 • Original venue sketches

| Venue | First design study |
|---|---|
| London Thames | Offset river gates followed by a climbing bend |
| Canary Wharf | Dockside slalom with an open-water escape line |
| Gibraltar | Coastal outbound sprint and offshore reversal |
| Heathrow proving ground | Closed synthetic training box above a cleared site |
| Victoria Harbour | Alternating offshore gates and crossing-height sectors |
| Kai Tak | Approach-inspired curved entry into a separate race box |
| Madeira | Sea-level sprint transitioning into a climb |
| Welsh Mach Loop | Terrain-aware valley checkpoints with mandatory escape gates |
| Folkestone | Offshore knife-edge pairs and a cliff-parallel return |
| Worldwide packs | Validate community venues against the same clearance tests |

Do not infer real-world route suitability. Depend on worldwide streaming, corrected terrain queries, buildings, obstacles, airport and aviation databases, and licence-cleared assets. Pin scenery versions for competitive parity. Keep racing separate from airport traffic and active challenge scenarios.

## AR10 • Live competition

Authoritative simulation timestamps determine race order. Synchronise clients to server ticks, buffer spectator views and archive race inputs, rulings and replay streams. Default to non-contact simultaneous competition. A separate collision class needs validated contact and lag policies. Provide race administration, session hosting, disconnect and restart rules, spectator moderation and independent rejudging.

## Programme dependencies

Reuse [challenge scoring](CHALLENGE_SCORING.md) and GC1 scenario lifecycle. GC13 can host AR8 submissions. [HC1–HC10](CARRIER_OPERATIONS.md) shares moving frames, weather and cameras. [VP1–VP10](VEHICLE_PROVING_GROUND.md) shares swept-contact evidence and replay checks. [Formula R1–R10](../DEVELOPMENT_ROADMAP.md) can share sector timing, telemetry and competition integrity while retaining vehicle-specific dynamics. Commercial distribution requires independent review of aircraft art, venue rights, terrain and database redistribution, online moderation, privacy and downloadable replays. No roadmap entry authorises implementation.
