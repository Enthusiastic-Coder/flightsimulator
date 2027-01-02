# Mechanical travel • Stage 4F-J2

## 4F-K3A experimental review

Retain ordinary authored stroke. Probes at 10/25/50 mm extra are sensitivity only. The opt-in 50 mm domain guard records the trial and terminates before accepting the state. At the A380 shared strike one main row predicts 634 mm excess. Do not infer material strength or usable stroke.

## Stage 4F-K3 review

See [K3](CONTACT_ARCHITECTURE.md). B3/B4 explicitly separate post-travel elastic demand from bounded strut storage. Sensitivity ratios are uncalibrated. Reject excess as evidence of safe deformation.

Use the [4F-K gate](../next-stage/STAGE_4F_K_BRIEF.md) after owner review. Research only. See [suspension timing](SUSPENSION_TIMING.md) and [structural contact](STRUCTURAL_CONTACT.md).

## Distinguish demand from stored deformation

The A380 front_wheel has 0.77 m unloaded reach, 0.36 m minimum, nominal 0.41 m travel and 0.60 m radius. The 7609 L3 row at 1.527735 m is overlap measured along the ground normal. The strut demand divides overlap by the negative axis-normal dot product. The visible separator and moving patch stop at the authored limit. Historical L3 nevertheless used normal depth directly for elastic storage. At normal incidence the implied potential is 18.142 MJ versus 0.288 MJ at full travel.

The impact-only B1 and B2 experiments use a frozen normal projection a above 0.2. For axial stroke s, the normal-coordinate limit is a s. Divide k and c by a². Bound deformation at this limit, with quadratic bump force above 80% and cubic bump energy. Retain geometric excess separately. B1 resolves the remaining velocity once after the compliant solve. B2 accumulates the total unilateral reaction inside the shared contact solve. At the boundary the rigid contribution is the excess over compliant support. Apply the resultant once at the compressed patch with its moment arm, wheel spin and brake reaction. There is no independently translating wheel mass, new geometry or restitution pulse.

## Evidence and limits

Calibration-only command after the executable: `--monitor-limits --math=M2 --study-spin=0 --stop-B2 --autothrust-contact OUT`. Use a new managed output, redirect diagnostics and select B0 for the historical L3 control and frozen comparisons, B1 for sequential, B2R for reverse order. Insert `--impact-mass=62500` before study-spin for A320. The principal T0 runs use a 60 Hz parent and 180 Hz leaves. Use `--leaf-hz=480` before mass to keep controller sampling fixed. Clock tests change the parent schedule too.

B2 eliminates the nominal pod strike but changes the trajectory before that encounter. Nominal A320 sampled peak is still 30.34 g against 21.17 g production and 55.75 g L3. Both B2 cases exhaust solver iterations. Inspect Body.csv for 100 ms velocity change and Trajectories.csv for sampled load. Preserve float-authored limits, report overlap and compare solver work separately from geometry replacement. Retain production and rollback safeguards.
