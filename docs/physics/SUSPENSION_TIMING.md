# Stage 4F-I • Suspension and time

[4F-J2](MECHANICAL_TRAVEL.md) retains 180 Hz as a comparison point. Parent samples miss short stop impulses. Compare per-leaf impulses, integrated velocity change and constraint exhaustion before changing schedules.

QtGameLoop measures nanoseconds. QtSimulatorWindow passes floating seconds into the world update. JSONRigidBodyCollection calls activation, before, update or replay and after. JSONRigidBody::onUpdateHelper recursively subdivides each parent by max(1,ceilf(rate × dt)), preserving parent loads for descendants. End-list forces execute per leaf. Particle advances velocity before position. Outer 30/60/120/240 Hz produced 150/180/240/240 Hz. Production remains unchanged.

Use a dedicated --runtime-flow-test output with --circle Audi --heathrow --circle-run --suspension-clock. SuspensionClock.h uses integer elapsed units for controlled schedules. T1 evaluates every group once per tick. T2 splits the innermost group and body update twice. The display interpolation probe never writes back. The F11 Ground Physics button compares isolated springs. These are experiments, not switches for a live aircraft.

Aircraft contact uses projected compression d, stiffness k and positive compression rate. Spring force k d, damping c d' min(1,d/0.012), stop 3 k max(0,d−0.8 stroke)²/stroke. Integrate to ½ k d² + k max(0,d−0.8 stroke)³/stroke before unilateral and model-specific load bounds. The Audi separator splits gravity, spring, bounded damping and constraints. Its hard stop can generate force proportional to 1/h. Compare impulse and work as well as peaks.

The prescribed 4F-F rig uses backward Euler with a separate quadratic stop. At 180 Hz, normal and severe residuals were −448.016 and −3342.712 J. A discontinuous 40 mm support change inserted 286.650 J at unchanged body state. Never book terrain replacement as physical deck work. Preserve linear, angular, spin, elastic, gravity, actual damping, brake and support terms separately.

The opt-in rolling and finite brake pair eliminates one variable inside a sticking sweep. If the pair exceeds the finite brake or friction limits it falls back to projected sweeps. At 180 Hz parking went from 10,980 capped leaves to zero, median eight passes. Both drop tests still hit the cap once. This does not resolve the separate B7 48-pass issue.

Carry T1 180 Hz and T2 180/360 Hz into [4F-J](../next-stage/STAGE_4F_J_BRIEF.md) as comparisons. Do not change production rates, inertia or guards on these results.

## Stage 4F-J review

The 4F-J observer predicts the requested fixed branch count for --impact-rate. The original split-rate observation failed before this correction. The matched 4F-I rig still produces drop, severe drop and step residuals near −448, −3343 and +285 J. SR22 initial pitch and height fit is diagnostic only.
