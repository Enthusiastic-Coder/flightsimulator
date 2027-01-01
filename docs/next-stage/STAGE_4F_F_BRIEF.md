# 4F-F • Integrated compliant suspension and structural contact

Scheduled after [4F-D2](STAGE_4F_D2_BRIEF.md). Proposed follow-up to [4F-A](STAGE_4F_A_BRIEF.md), [4F-D](STAGE_4F_D_BRIEF.md) and [4F-E](STAGE_4F_E_BRIEF.md). No implementation is authorised by this brief.

At 350 t the split stop closed individual contacts but varied by 29.87% in integrated normal impulse and 24.42% in biased depression. At 300 t D reached 110.47 g at 120 Hz and P reached 120.40 g at 240 Hz. Wheel reactions were prescribed during the structural solve. A resolved point velocity did not establish a converged trajectory.

Resolve normal compliance, separator motion, wheel spin, bounded brake capacity and unilateral hull reactions in one consistent leaf response. Identify active and newly closing neighbours. Reconcile continuous moment limiting with full impact delivery. Track actual work, stored energy, damping, wheel heat, relative surface velocity and applied angular impulse in common frames. Test both rotating and translating support and preserve the historical guards.

Repeat 300, 350, 400 and 500 t cases with the correct launch speeds, including 177 kt at 400 t. Compare 30–240 Hz, actual leaf durations, order permutations, impulse, loaded duration, support transfer, rebound and trajectory endpoints. Retain guard-censored controls, 4F-D circular braking failures, Harrier underside and SR22 tipping cases. Require independent reference agreement and unchanged airborne controls before production review.

## Offline inputs

Run tools/Storage.cmd preflight before authorised engineering work. Follow the [offline guide](../calibration/CODEX_STORAGE_WORKFLOW.md) for previews and reporting.

Use [managed storage](../calibration/STORAGE_MANAGEMENT.md) with 4F-A geometry, impulse, order and timestep controls, 4F-D wheel and braking failures, 4F-E tipping and Harrier evidence, ground, mass, airborne and native controls in the [catalog](../../tools/offline_baselines.json). Recheck the eleven pinned 4F-D2 controls before 4F-F. Stage large sweeps sequentially. Flag absent releases individually.

## Inputs from brake and inversion research

Start independently of ABS. Reproduce 4F-D2 Focus and Failure before altering constraints. Use 4F-D2 Review and the original stored loop controls. Close the angular reaction of carrier, spin and brakes without adding wheel mass twice. Couple normal reactions, droop, compliance, damping and stop storage with multiple tyre and structural impulses. Track linear momentum, angular momentum, signed moving-deck work and penetration correction across leaf boundaries. Require continuous feature identity through overlapping ribbons. Inspect F2_100 around 0.033 and 0.10 s. Keep wrong faces, post-ramp guards, rollover and missing crash support visible. Include carrier foundation fixtures, A380 pod, A320 engine, SR22 pitch and Harrier underside/tail contacts. Distinguish scripted wheel constraints from whole-vehicle evidence. Preserve legacy production, passive controls and new opt-in comparisons.

## Investigation outcome

Keep the [joint solver](../physics/CONTACT_ARCHITECTURE.md) optional. Follow up with persistent manifolds, impact-time isolation, convergent complementarity, consistent wheel transport and a powered whole-body work ledger. Keep [4F-G](STAGE_4F_G_BRIEF.md) separate.
