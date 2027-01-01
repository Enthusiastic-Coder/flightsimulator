# 4F-I • Suspension energy, geometry and convergence

Use Standard testing by default under [AGENTS.md](../../AGENTS.md). Include the full fixed-timestep comparison even if that extends the indicative duration.

Reproduce the 180 Hz normal and severe drop residuals near −448 and −3343 J. Abrupt support height change inserted approximately 285 J even with frequency refinement. The historical 180 Hz parking test exhausted all 128 iterations on each of 10,980 leaves. Distinguish this from the separate B7 48 iteration maximum.

Log spring, stop, damper, contact transitions, line of action, support and geometry-change work. Separate warm-start impulses, projection and physical work. Measure redundancy, conditioning, complementarity, order and block solves at matched error, including reset and changing active sets. Preserve unloaded wheels and finite spin torque. Require whole trajectory closure and individual contact residuals before generalisation.

## 4F-H dependency for suspension

Retain R0 paired with R3 or R4. Separate damper work, elastic and bump-stop energy, transition geometry work, and world impulse residual. Resolve redundant constraints, iteration exhaustion at parking and discontinuous support height before attributing losses to angular integration. Record conditioning, active set, warm starts and block convergence.

## Required H2 follow-up • fixed timestep and limits

Compare variable outer-frame subdivision and existing force-group scheduling with a fixed-step accumulator, independently substepped suspension and rendering interpolation. Run fixed 120, 150, 180, 240, 480 and 960 Hz, including irregular graphical intervals with identical simulation-time input histories. Log actual leaf durations, group evaluations, changing support geometry, suspension elastic and stop energy, damping work, static equilibrium residuals, redundant constraints and parking iteration exhaustion.

Quantify every activation of the legacy 8e8 N and 1e8 N m guards, and the distinct 1e8 rad/s guard. Separate force impulses from independently routed angular impulses. Establish stable compliant response and energy accounting before eliminating unjustified clipping in collaboration with 4F-J. Preserve fail-fast invalid-state protection.


## Stage 4F-I update

Investigation completed. See the [findings and remaining limits](../physics/SUSPENSION_TIMING.md). No production switch.
