# STRUCTURAL CONTACT

## 4F-K3A experimental review

MAX_FORCE remains in production. Do not bypass torque clipping alone. Require a valid simultaneous incoming manifold, external angular impulse exactly once, verified geometry and energy across release and contact changes. Monitor the distinct 800 MN force, 100 MN m torque, 1e8 rad/s and joint validity paths separately.

## Stage 4F-K3 review

The historical 350 t pod strike remains a clipping reference. Do not score absence of that strike on a different flight path as a fix. See [K3](CONTACT_ARCHITECTURE.md).

See [4F-J2 travel and wrench transfer](MECHANICAL_TRAVEL.md). A reduced pod depth alone does not validate the support mechanism.

Engineering evidence from AirbusStage4FStructuralContact_20261231_130331_050. Historical file names in these notes are relative to that evidence set. See the [archive inventory](../calibration/ARCHIVE_INDEX.csv).

## Force generation and integration

SpringForceGenerator queries height at separatorPosition, then supplies point velocity, local attitude and gravity to SpringModel. The local spring frame removes the support rotation. The 300 kg separator evolves under gravity, elastic force and damping. A380 pod travel uses 0.10 / 0.15 / 0.20 m minimum, equilibrium and length. Stiffness derives from channel × 9.80665 / 0.05, pod viscous coefficient is zero and e is zero. A reduced-mass separator collision precedes the ground clamp. Only a residual intrusion below minimum travel with closing speed produces positive body-stop tension. Spring, damping, separator stop and body stop are recorded independently. The raw elastic term may be negative at overextension. Only positive resultant tension contributes. Both tangents are independently limited at tan(20°) times normal load. Resultant tangential force can exceed a circular cone of that coefficient.

At each solver leaf the stop sends j/dt through the ordinary spring-force path and the integrator multiplies the summed force by that same dt. There is no second direct velocity kick. Force and moment are accumulated from the leaf's starting velocities. Next leaf evaluation uses the new velocities. Simultaneous springs do not solve for each other's impulses. Consecutive positive stops can represent persisting closure. No separating body stop was observed across 144 primary trajectories. A loaded wheel and a loaded pod have distinct application points. The same physical normal motion can still receive excess correction when independent constraints respond concurrently.

At Stage 4F only --stop-A, --stop-C and --stop-H preceding --autothrust-contact selected the study. Production keeps Study::Off. This leaves wheel paths, feedback and the calibrated controller unchanged. The recorder uses the optional StepImpulseAudit observer after integration. The F11 Ground Physics checkbox defaults off. The original 4F view used amber loads and cyan normal projections. See the revised 4F-A legend below. The anchor and each normal are label-specific. The limited torque is the net rigid-body torque. The F11 view shows the last sampled branch only. Fast impacts can be missed. Replay has no synthetic load history. Read the branch CSVs for transients.

## Contact geometry and velocity

The model uses right +X, up +Y and forward −Z. ContactGeometry lists explicit nonwheel spring anchors with numeric triples from vehicle constructors. A380 indices 0 through 3 map to telemetry suffixes 1 through 4. Four distinct anchors form two left/right pairs with two absolute stations at (26.4,2.33,−1.83) and (14.8,1.18,−10.72) m. The A320 uses (±5.83,0.6,−4.13). Propulsion attachment points differ from ground contacts. No point was moved.

MeshComparison triangulates nearby faces of the local TrackerA380/a380.obj and TrackerA320/a320_1.obj after applying the TrackerAircraftExterior alignment. Closest triangle distances for the four A380 anchors in order are 0.842, 0.266, 0.276 and 0.826 m. Both A320 anchors are 0.217 m from the cowling. At the historical normal the lowest nearby left outer projected surface is about 0.071 m above the force anchor. The height query uses the spring separator endpoint displaced down body Y. The velocity and lever arm use the force anchor. A graphical surface point need not equal either one. These are approximate contact proxies. No watertight hull or exact collision patch was established. The comparison search uses triangle boxes intersecting ±3, ±3 and ±7 m of each anchor, with polygon fans and nearest segment or interior projection. It includes all nearby groups, including wheels. No LOD-specific animation is inferred.

For the original leaf, the arm is (−26.393423,−4.049847,1.138354) m from CG. Ground normal in body axes is (0.102486,0.984049,−0.145413). Use body CG velocity plus omega cross arm. Dot that point velocity (0.772457,−12.241835,−46.020826) with the unit normal. The result −5.27536348 m/s matches the legacy closing rate. The gap −0.154792 m includes the global HeightData offset −0.15 m. The underlying queried endpoint height was about −4.79 mm, with pre-step separator 0.20 m. Never interpret the gap as penetration of the rendered skin. A contact flag at gap ≤0.1 m may coexist with zero force.

A320 and A380 use pod, wing, tail and fuselage springs. Harrier has separate structural anchors and aircraft-wheel compliant stops. Audi has eight structural anchors and four wheels. SR22 declares three wheel generators and no corresponding belly spring in SR22RigidBody. Carrier provides support geometry. Its moving-surface velocity convention was not changed. The legacy path adds the returned surface velocity after local transformation. Agreement is established for stationary terrain. Check whether a moving provider returns velocity or a relative correction before changing that sign.

## Angular accounting

The production integrator first advances translation with the complete world force. For rotation it transforms the total moment into the pre-update body frame. If any component exceeds 100 MN m in magnitude it normalizes the entire vector to 100 MN m. It then integrates I Δω = (M_applied − ω × Iω) dt, followed by the normalized quaternion increment using the updated angular velocity. The limiter changes the wrench. World angular momentum is compared using each boundary's own orientation. AngularMomentumBalance records the Euler equation residual separately from the world change. A small Euler residual demonstrates implementation consistency only.

For the original three-leaf interval ending at 46.15 s, the integrated raw moment has magnitude 19,448,407 N m s. The limited world integral has magnitude 1,207,165 N m s and measured world change 1,207,300 N m s. The vector residual against applied torque is 271.42 N m s. Against raw torque it is 18,322,820 N m s. There is no conservation claim. For leaf 3 alone the corresponding magnitudes are 18,878,573, 555,556 and 555,647 N m s. The pod's long arm and 730,110 N s primary normal impulse dominate. Tangential impulse magnitude for that pod is 375,811 N s. Main wheel normal reactions also total about 4.72 MN. The left wing and rear body are loaded. Neither the limiter nor the separate wheel reactions can be attributed to the pod alone.

The isolated normal-only effective-mass impulse would stop the point exactly without clipping. Applying the unchanged limiter to that impulse leaves approximately 3.548 m/s inward motion. Legacy in the same virtual probe leaves 3.046 m/s inward. The actual full leaf still closes at about 2.999 m/s on a frozen normal. These are different counterfactuals. Even a correct scalar K cannot force the coupled clipped update to obey the single-contact restitution equation.

## Candidate decision

| Policy | Stop mass | Peak resultant MN | Peak sampled depression m | Normal impulse MN s | Closing clusters | Limited leaves | Legacy peak g |
|---|---|---:|---:|---:|---:|---:|---:|
| A | Assigned |147.81|0.209|3.601|9|50|36.16|
| C | Instantaneous effective |112.64|0.239|3.664|9|20|26.90|
| H | Effective × dt/(dt+0.05 s) |11.02|0.308|1.914|20|24|7.00|

Full 350 t Stage 4C bounce, 60 Hz, P0. Peak resultant is the largest vector magnitude of any individual structural spring including tangents. Normal impulse sums scalar positive normal impulses over all structural sites. Event clusters group adjacent positive stops by site. H is a diagnostic relaxation over nine 60 Hz solver leaves. The arbitrary comparison time is not a calibrated material property. The largest outer-pod stop contributions in these trajectories are 131.42, 99.73 and 9.80 MN, at different times. Keep A for compatibility. Reject C and H for promotion.

| Rate | A impulse MN s | C impulse MN s | H impulse MN s |
|---|---:|---:|---:|
|30|3.917|3.506|2.250|
|60|3.601|3.664|1.914|
|120|3.496|3.653|1.617|
|240|3.185|4.352|0.885|

At 60 Hz the five initial perturbations gave peak legacy readings from 8.86 to 36.16 g in A, 16.72 to 26.90 g in C and 6.82 to 7.91 g in H. At 400 t the 60 Hz reading went from 22.10 to 23.65 g in C. At 300 t A and C reached flight guards at every tested rate. H completed with excessive intrusion, including 0.852 m gap depression, 33 clusters and 164 limited leaves at 60 Hz. At 500 t switching stop policy had little effect. No policy demonstrates acceptable convergence and penetration simultaneously.

B was unnecessary on the audited static support. D and E were not applied because the original closing sign and leaf duration were verified. F is investigated by the separator and penetration sweeps. G is the offline four-contact complementarity comparison. It uses Kij = ni·nj/m + (ri × ni)ᵀ I⁻¹(rj × nj) and projects each scalar impulse to nonnegative values in forward and reverse order for 1, 16 and 128 sweeps. Dependent constraints can redistribute impulse. Do not equate a small difference in total impulse with identical distributions. No new production solver, friction policy, restitution or penetration correction was adopted.

## Reproduction and decision

The 350 t strike at 46.15 s uses assigned 138,400 kg versus isolated 105,092.69 kg, giving 730,110 versus 554,402 N s. Read the [4F-A brief](../next-stage/STAGE_4F_A_BRIEF.md) for formulas, timestep controls and total-vector limit. Both C and H were rejected. Retain A as comparator and study Off in production.

## Stage 4F-A • 2026-12-31

The external outer left A380 pod is at (-26.4, 2.33, -1.83) m. At 350 t the CG-relative arm was (-26.393423, -4.049847, 1.138354) m. Velocity uses the anchor. Ground height uses the separator endpoint and includes a 0.15 m bias. A -0.154792 m reading represents about 4.79 mm of endpoint intrusion. Neither that reading nor separator travel measures penetration of the rendered nacelle.

The lab collects only transmitted, bottomed positive body stops. Internal free-separator stops can occur above ground. The 138400 kg assigned channel stays fixed after loading. With a_i = r_i × n_i, K_ij = n_i·n_j/m + a_i·I⁻¹a_j. The trial iterates nonnegative normal impulses with projected tangent disks, at most 32 sites and 128 sweeps. Wheel forces and compliant sites remain prescribed. K passes the joint wrench through the combined limiter. D limits continuous torque and restores the full impact moment once. P additionally requests up to 0.25 m/s separation. None is a production selection. See the [handover](../SESSION_HANDOVER.md) for failed trajectories and archive paths.

## Experimental strike batch

The [4F-F laboratory](CONTACT_ARCHITECTURE.md) separates the angular strike impulse from the normal torque limiter. It retains the authored separator and does not resolve sustained hull contact. Keep all historical references.

## Stage 4F-J review

In the frozen body basis use u=v+ω×r−vDeck−ωDeck×rDeck, outward n and closing u·n<0. K=1/m+(r×n)·I⁻¹(r×n). Sum both bodies for dynamic pairs. Apply J=n max(0,−(1+e)u·n/K) with ΔH=r×J. Multiple rows share generalized velocities. No independent full mass per contact.

The A380 engine pod minimum is overwritten to 0.1 m. Excess is max(0,0.1−separator−gap). Historical 46.1333 s leaf 3 requested 18.879 MN m s net but received 0.556. Frozen unrestricted replay still opens at 1.43 m/s. The live fork starts at the same parent, two leaves before that peak. L2 predicts clearance crossings, keeps hull compliance and substitutes coupled wheel and stop impulses with continuous clipping. M2 L3 integrates continuous torque separately, removes arbitrary clipping in the guarded fixture and transports the angular impulse once. Pod excess falls from 110.79 to 1.71 mm, without resolving gear penetration or load convergence.

Keep L3 restricted to calibration. Use --monitor-limits --math=M2 --study-spin=0 --stop-L3 --autothrust-contact OUT. Substitute --stop-L3R for reversed order. Add --impact-rate=360 before --study-spin for 180/360. Prescribed deck tests subtract surface point velocity. The live moving-provider contract remains unverified. See [gate](../next-stage/STAGE_4F_K_BRIEF.md).
