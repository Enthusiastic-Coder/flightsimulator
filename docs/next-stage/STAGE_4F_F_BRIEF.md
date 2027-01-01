# 4F-F • Integrated compliant suspension and structural contact

Scheduled after [4F-D2](STAGE_4F_D2_BRIEF.md). Proposed follow-up to [4F-A](STAGE_4F_A_BRIEF.md), [4F-D](STAGE_4F_D_BRIEF.md) and [4F-E](STAGE_4F_E_BRIEF.md). No implementation is authorised by this brief.

At 350 t the split stop closed individual contacts but varied by 29.87% in integrated normal impulse and 24.42% in biased depression. At 300 t D reached 110.47 g at 120 Hz and P reached 120.40 g at 240 Hz. Wheel reactions were prescribed during the structural solve. A resolved point velocity did not establish a converged trajectory.

Resolve normal compliance, separator motion, wheel spin, bounded brake capacity and unilateral hull reactions in one consistent leaf response. Identify active and newly closing neighbours. Reconcile continuous moment limiting with full impact delivery. Track actual work, stored energy, damping, wheel heat, relative surface velocity and applied angular impulse in common frames. Test both rotating and translating support and preserve the historical guards.

Repeat 300, 350, 400 and 500 t cases with the correct launch speeds, including 177 kt at 400 t. Compare 30–240 Hz, actual leaf durations, order permutations, impulse, loaded duration, support transfer, rebound and trajectory endpoints. Retain guard-censored controls, 4F-D circular braking failures, Harrier underside and SR22 tipping cases. Require independent reference agreement and unchanged airborne controls before production review.

## Offline inputs

Use [managed storage](../calibration/STORAGE_MANAGEMENT.md) with 4F-A geometry, impulse, order and timestep controls, 4F-D wheel and braking failures, 4F-E tipping and Harrier evidence, ground, mass, airborne and native controls in the [catalog](../../tools/offline_baselines.json). Retain 4F-D2 results locally when available and pin them before 4F-F. Stage large sweeps sequentially. Flag absent releases individually.
