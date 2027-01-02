# Stage 4F-K3B — Mechanical Contact Transitions, Rank-Aware Constraint Resolution and MAX_FORCE Retirement

Provisional position after 4H and before Stage 5. Gate contact-dependent landing calibration and autoland validation on these results. Airborne feedback research can continue separately. Start from the [K3A record](../physics/CONTACT_ARCHITECTURE.md) and preserve the isolated midpoint and discrete-work references.

## Transition and capacity tests

Replay the first physically inadmissible suspension event from the same incoming state. Track persistent feature identities through activation, separation, changing geometry and support-reference replacement. Account for stored energy at every transition. Resolve orphaned spring energy explicitly. Distinguish continuous moving support work from an instantaneous geometry edit.

Separate radial tyre deformation, suspension bottoming, mechanical stops and structural compliance. State a sourced or provisional validity domain for each. Report destructive impacts outside the model with incoming momentum and energy intact. No unlimited compliance or hidden displacement clipping.

## Rank and closure

Reproduce SR22 exhaustion and the approximately 1.21e15 condition number. Replay redundant wheel rows and nearly singular systems with rank-aware block solves, reversed and shuffled order, cold starts and scaled warm starts. Check force and moment equilibrium independently of individual reactions. Compare net wrench, motion, complementarity and physical residuals. Require ordinary parking and touchdown convergence, Harrier wheel-only equilibrium and full aircraft plus structural convergence. Retain unresolved episodes.

Close the aircraft ledger across spring and bump-stop energy, discrete elastic work, contact transitions, brake heat, tyre slip, gravity integration, structural impulse work, moving support and angular momentum. Include simultaneous impulse cross terms. Compare the same contact episode at 180, 240, 480 and 960 Hz before comparing full trajectories.

## Conditional limiter retirement

Audit each path independently with requested and applied values, units and first divergence.

| Path | Historical check |
| --- | --- |
| ForceGenerator.cpp | approximately 800,000,000 N |
| RigidBody.cpp torque | approximately 100,000,000 N m |
| RigidBody.cpp angular rate | approximately 100,000,000 rad/s |
| JSONRigidBody.cpp | joint-contact force validity guard |

Require effective contact mass, physical mechanical reactions, paired linear and angular impulses, stability across integration rates, momentum and energy closure, explicit numerical failure handling and a tested historical rollback before any retirement. Keep physical actuator limits, friction envelopes, finite and geometry checks and emergency guards. Do not substitute arbitrary constants. Independently validate each removal against nominal and adverse regression cases.
