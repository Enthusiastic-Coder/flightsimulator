# 4F-F • Experimental contact architecture

## Stage 4G experimental review

[4F-K3B](../next-stage/STAGE_4F_K3B_BRIEF.md) must resolve contact transitions and rank deficiency before conditional limiter retirement. 4G excludes loaded intervals from primary F4 measurements. A smaller controller reading cannot validate mechanical impacts.

## 4F-K3A experimental review

Diagnostic only. JointLab::TangentBlock eliminates the finite brake impulse, solves the two tangent coordinates with a common disk multiplier and tests brake bounds. It couples rows by existing body updates. No extra sweep budget. On the fixed Audi rig at 180 Hz six-axis exhaustion fell from 540/540 to zero. Asymmetric bumps still exhaust. Midpoint work is tested on this rig only. Use --rig-block, --rig-mid, --rig-reverse and --rig-shuffle (cyclic permutation). K3A Airbus --k3a-block is end-step B3 with the block. --k3a-limit rejects outside-domain trials instead. No change to ordinary startup. At 46.133333 s leaf 3, the X60/X65 identical incoming B3 impulse gives angular balance error 383.27 versus 4.82e-9 N m s for R0/R5. This does not validate structural demand. See [energy](ENERGY_AND_MOMENTUM.md) and [travel](MECHANICAL_TRAVEL.md).

## Stage 4F-K3 review

Start normally for K2 M2/R0/T0. For an isolated A320 replay use a new output folder with `--monitor-limits --leaf-hz=180 --impact-mass=62500 --study-spin=0 --stop-B3 --autothrust-contact OUTPUT`. Omit the mass option for 350 t. B2 is the rigid control. B3 and B4 add 4x and 16x incremental backing stiffness beyond stroke with continuous preload. B3R reverses sweeps. B0K freezes the first predicted bottom and hull batches under B0 and compares B0 through B4. They are different incoming states from the production pod strike. Ground Physics has an isolated single-patch probe only.

Structural rows retain the existing strut force and replace the excess stop with unilateral elasticity after swept clearance. Wheel trial forces are removed before the coupled solve. Linear impulses enter through the leaf wrench. RigidBody splits the angular kick under the unrestricted experiment with numerical guards. No independent tyre compliance or calibrated damage law. Read [energy](ENERGY_AND_MOMENTUM.md) before comparing force and impulse.

## 4F-K2 schedule boundary

See [timing](SUSPENSION_TIMING.md). The live opt-in fixed scheduler sets the existing subdivision probe for each world tick. It never enables TravelLab, StaticSupport, JointLab or unrestricted impact mode. Contact and display state remain separate. Count all updated bodies when interpreting live leaf totals.

The default chain remains JSONRigidBody, registered generators, RigidBody and its torque limiter. WheelSpringForceGenerator and SpringModel sample support, suspension and tyre forces. SpringForceGenerator and StructuralContact supply separate hull reactions. The [force audit](FORCE_MEASUREMENT.md) distinguishes a leaf force from the outer interval impulse.

## Opt-in calculation

Run --stop-J or --stop-S with --autothrust-contact and a fresh output path. The scoped batch owns no aircraft-persistent state. At positive structural strikes only, it replaces the hard stop and re-evaluates eligible loaded wheels from trial information. The initial velocity includes the existing external wrench. One set of contact impulses changes translation and rotation. Only the contact part bypasses the general torque limit. J uses a unilateral impact row, S a compliant row. Quiet flight and normal wheel leaves keep the legacy integration. Neither is a full persistent hull manifold.

In a common frame let r be the CG to patch vector. The entering velocity is v + ω × r minus support translation and support rotation at the patch. With s = tangent × normal the absolute wheel angular momentum is −Iωw s. A longitudinal impulse x changes wheel momentum via I Δωw = drive − brake − R x. Add s I Δωw to the chassis angular update with r × J. Relative rolling speed is vpatch · t − R(ωw + ω · s). The brake bounds the relative spin impulse. No extra translational mass is introduced.

A scalar direction has inverse mass 1/m + (r × n) · I⁻¹(r × n). Shared velocities couple rows. Project accumulated tangential response inside μJn. For end-depth d use elastic force k[d]+ + B[d−d0]+² and potential k[d]+²/2 + B[d−d0]+³/3. Damping uses relative end speed with unilateral release. No vehicle teleport or imposed trajectory. Verify kinetic change with impulses against mean pre/post velocities including spin and separately track deck work.

## Bounds

The proving road adds reach filtering (8), joint dynamics (9), continuity across strips (10) and combined continuity and joint dynamics (11). Compare against mode 6. These selectors belong to the laboratory. The 22-case rig is small-angle with fixed arms. Contact transport, changing normal bases, sustained partial support, active power sources and full deformation are incomplete. Never interpret frozen closure as whole-vehicle energy conservation.

See [handover](../SESSION_HANDOVER.md) for the job and [next braking stage](../next-stage/STAGE_4F_G_BRIEF.md). Before production require measured material data, convergent impacts, body and wheel momentum transport, a justified separation law, correct support identity and guarded reset tests.

## 4F-G • controller boundary

BrakeStudy::Policy::control points into the synchronous study only. No structural branch is required. Sample once before the axle or coupled solve. Never advance pressure per solver iteration. Do not infer convergence from short parking drift. Preserve the 4F-F 128-iteration and B7 48-iteration observations separately.


## Stage 4F-I update

See the [paired rolling and brake experiment](SUSPENSION_TIMING.md). The historical sequential solver remains selectable and unchanged by default.
