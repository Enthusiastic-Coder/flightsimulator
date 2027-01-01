# Stage 4F-I • Suspension and time

## Stage 4F-K3 review

K3 retained T0. Leaf-only B3 sweeps with 60 Hz parents are distinct from live T1. The 480 to 960 Hz impulse spreads fail the 2% gate. Neither 180 nor 240 Hz is approved for impact loads.

## 4F-K2 • current operating instructions

Launch without switches for production K2/M2/R0/T0. Use `FlightSimulator.exe --timing=T1-180-interp` for a separate experimental process. Remove `-interp` for raw display. T1 accepts 120, 150, 180, 240, 480 or 960. T2-180 splits just the last force group twice. Use a single timing option before any explicit physics profile. Restart without arguments to restore production. Historical arithmetic uses `--physics=K0`. The timing option governs the live loop. Direct calibration drivers own their own integration calls. F11 Rigid Body / Rotation displays mode and credit diagnostics.

QtGameLoop samples monotonic elapsed nanoseconds. SimulationTiming.h credits elapsed × Hz and charges 10^9 per tick, preserving debt above 32 updates per paint. Pause stops the clock. Changes of body, airport, reset or replay eligibility create a new epoch on detection. Continuous queued keys use ceiling boundaries. Immediate UI and analog polling remain separate. QtSimulatorWindow updates the world for each whole tick. PresentationPose.h blends completed focused-body and camera positions and short-arc quaternions for eligible draws. The ideal display trails wall time by 1/hz seconds. Playback, handheld camera and export bypass blending. RecordingScope coalesces newly appended records within 60 Hz bins without changing the binary schema.

The dedicated suspension-clock study now uses the live clock arithmetic. Ticks.csv contains a cumulative FNV-1a state signature on each outer update, Schedule.csv contains per-frame timing and load diagnostics. Compare mode, rate and tick ordinal before matching. The historical 720000-unit fixture remains for the original CTest. Use --static-study --tick-park on the separate circle harness for fitted SR22 and prescribed-contact runs. A suffix of 99 means a 5 degree cross slope. No solver changes are enabled during ordinary play.

[4F-J2](MECHANICAL_TRAVEL.md) retains 180 Hz as a comparison point. Parent samples miss short stop impulses. Compare per-leaf impulses, integrated velocity change and constraint exhaustion before changing schedules.

QtGameLoop measures nanoseconds. QtSimulatorWindow passes floating seconds into the world update. JSONRigidBodyCollection calls activation, before, update or replay and after. JSONRigidBody::onUpdateHelper recursively subdivides each parent by max(1,ceilf(rate × dt)), preserving parent loads for descendants. End-list forces execute per leaf. Particle advances velocity before position. Outer 30/60/120/240 Hz produced 150/180/240/240 Hz. Production remains unchanged.

Use a dedicated --runtime-flow-test output with --circle Audi --heathrow --circle-run --suspension-clock. SuspensionClock.h uses integer elapsed units for controlled schedules. T1 evaluates every group once per tick. T2 splits the innermost group and body update twice. The display interpolation probe never writes back. The F11 Ground Physics button compares isolated springs. These are experiments, not switches for a live aircraft.

Aircraft contact uses projected compression d, stiffness k and positive compression rate. Spring force k d, damping c d' min(1,d/0.012), stop 3 k max(0,d−0.8 stroke)²/stroke. Integrate to ½ k d² + k max(0,d−0.8 stroke)³/stroke before unilateral and model-specific load bounds. The Audi separator splits gravity, spring, bounded damping and constraints. Its hard stop can generate force proportional to 1/h. Compare impulse and work as well as peaks.

The prescribed 4F-F rig uses backward Euler with a separate quadratic stop. At 180 Hz, normal and severe residuals were −448.016 and −3342.712 J. A discontinuous 40 mm support change inserted 286.650 J at unchanged body state. Never book terrain replacement as physical deck work. Preserve linear, angular, spin, elastic, gravity, actual damping, brake and support terms separately.

The opt-in rolling and finite brake pair eliminates one variable inside a sticking sweep. If the pair exceeds the finite brake or friction limits it falls back to projected sweeps. At 180 Hz parking went from 10,980 capped leaves to zero, median eight passes. Both drop tests still hit the cap once. This does not resolve the separate B7 48-pass issue.

Carry T1 180 Hz and T2 180/360 Hz into [4F-J](../next-stage/STAGE_4F_J_BRIEF.md) as comparisons. Do not change production rates, inertia or guards on these results.

## Stage 4F-J review

The 4F-J observer predicts the requested fixed branch count for --impact-rate. The original split-rate observation failed before this correction. The matched 4F-I rig still produces drop, severe drop and step residuals near −448, −3343 and +285 J. SR22 initial pitch and height fit is diagnostic only.

### K3 Audi presentation addendum

AudiPresentation.h unwraps the legacy 360 radian wheel reset in display space and samples travel, steer and phase at the chassis alpha in live drawing. The old 106.48 degree jump repeated about every 128 m. Across 6680 scripted swaps the blended chassis and camera stayed paired. At 180 Hz discrete travel error SD was 119 mm versus about 0.5 mm blended. No evidence of a 193 mm mixed-state chassis step. See FrameAudit/AudiStutter.md in the combined Review for capture stalls, display assumptions and limitations.
