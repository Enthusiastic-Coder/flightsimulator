# Aircraft geometry and 3D wind tunnel • 4G-C

## Stage 4G-C2 • 2027-01-02

The 4G-C operating notes below describe the previous version. Use the linked guide for the additional six-axis modes, opt-in flight profiles and selection behaviour. See [equilibrium and laboratory guide](../physics/GEOMETRY_C2.md).

## Using the laboratory

Open F11 → Wind Tunnel. Select Tunnel and A320, A380 or SR22. Use Reset for a fresh condition. The aircraft in this view is isolated from ordinary flight. Set mass in kg, altitude in metres, true speed in m/s, configuration, gear and air path in degrees. Keep lateral inputs, rates, wind, spoilers and custom devices neutral for trim. Evaluate condition samples a frozen state. Solve trim finds alpha, throttle and stabiliser (SR22 manual trim). The preview uses rounded fields. Check residuals before interpreting a root. The side camera stays body aligned even for a descent. Use pitch = air path + body alpha for still-air wings-level comparison.

For example select A320, 55000 kg, 500 m, 72 m/s, FULL, gear down, −3° air path. Solve with offsets zero, then set Wing offset −2° and solve again. Independent wing and tail offsets rotate section normals by ±4° maximum about body X at fixed application points. They leave original corners, lever arms and polar tables intact. They measure sensitivity, without installing a replacement wing. Return both offsets to zero or Reset. Select Off to leave. No settings promote these angles to ordinary flight.

Choose panel boundaries, normals and chords. Cyan marks the original chord, yellow the effective direction about quarter chord. Select a panel by number to inspect area, velocity, loads, moment, wake and CG arm. Orbit by dragging, right-drag to pan, wheel to zoom, or choose Above, Side, Front or Rear. Use the existing layer, vector scale, seed, particle, animation, sweep and CSV controls. Ambient streamlines and optional induced estimates have no CFD interpretation. Angles of movable surfaces include their current deflection. The mesh may obscure internal lines. Compare the numerical sections separately. There is no independent local mesh probe in the viewport.

## Source and reproduction

TrackerAircraftExterior.cpp defines TrackerA320/a320 and TrackerA380/a380 translations (0,.05,.72) and (0,.05,−.83) m. SR22/sr22 has zero translation. AircraftObjMesh.cpp pretransforms Assimp vertices then adds the registration. These aircraft use unit scale. The simulator uses +X right, +Y up and −Z forward. Body X positive rotation raises the nose. QtSimulatorWindow passes minus Euler X to the PFD. Camera look angle is independent. A mesh chord, body datum and zero-lift line are three separate references.

BA320RigidBody.cpp and BA380RigidBody.cpp construct named wing and tail generators from simulator body descriptions. SR22RigidBody.cpp loads the SR22 polars, physical surfaces and propeller. Tracker OBJ replacement does not regenerate these panels. In AeroSectionSubElementForceGenerator::onApplyForce the section velocity includes local rotation and subtracts induced flow. The forward-flow alpha is asin of the normal dotted with negative unit velocity. Profile, induced and control drag act against relative motion. The pressure-area factor uses the normal and projected chordwise components. The force arm about CG and intrinsic moment both matter. Inspect A320CleanAerodynamics, A380CleanAerodynamics, high-lift adapters, SR22Reference and the loaded tables before fitting a new slope or offset.

From the build working directory run FlightSimulator.exe --geometry-study DIRECTORY. Create a fresh directory with requests.txt first. Outputs are overwritten. Each whitespace-delimited row contains

```
id model massKg cg altitudeM tasMps pathDeg config gear wingDeg tailDeg mode alpha elevator trim powerPct beta qRadSec Hz seconds
approach 0 55000 0 500 72 -3 5 1 0 0 2 0 0 0 0 0 0 180 10
```

Model 0/1/2 selects A320/A380/SR22. CG −1/0/+1 requests forward/authored/aft. Airbus configurations 0–5 are clean, 1, 1+F, 2, 3 and FULL. SR22 uses 0–2. Mode 0 samples supplied controls. Modes 1–3 solve longitudinal equilibrium, 2 and 3 capture panels and 3 adds the requested pitch rate after the solve. Use zero beta for trim. Use unique simple IDs. Forces.csv includes IAS proxy in m/s and pre-limiter longitudinal force and moment. Groups.csv follows ForceGroup enum order. Panels.csv contains raw corners and neutral/control normal before study offset. Flight.csv reports sampled motion and actual leaf duration. From the repo run python tools/measure_sections.py build/perf-relwithdebinfo/Models NEW.csv with NumPy, or omit arguments for synthetic checks.

## Disposition

At half left wing semispan the measured visual/physical section chords were −4.25/+2.90°, +1.13/+2.91° and −0.02/0.00°. The A380 tail discrepancy is material. At 55000/350000/1400 kg, 500 m, FULL, 72/76/46 m/s the −3° approach roots gave −1.73/−2.63/+0.05° body pitch. This does not uniquely identify erroneous incidence. Lower speed, zero-lift changes and device lift also affect pitch. See the managed 4G-C report and Sections.png. Do not change production incidence. The A320 −2° wing trial failed withdrawal sooner. The SR22 longitudinal root does not establish lateral equilibrium. Preserve 4G-B gates and isolate six-axis balance before more calibration.
