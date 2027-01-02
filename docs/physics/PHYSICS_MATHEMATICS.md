# Physics mathematics after 4F-H2

## Stage 4G experimental review

Preserve M2 and SDK-M1. [4F-K3B](../next-stage/STAGE_4F_K3B_BRIEF.md) must retain the SR22 condition estimate near 1.21e15 and evaluate rank, net wrench and order sensitivity before removing guards. SDK-M2 remains diagnostic only.

The published [SDK-M1](../next-stage/SDK_M1_BRIEF.md) changes legacy 3x3 inversion. [SDK-M2](../next-stage/SDK_M2_BRIEF.md) will separately assess 4x4 transforms and fast paths after Stage 4H.

## Current policy • 4F-K1

QtMain selects profile K2 on ordinary startup. M2 uses double GLM vector, matrix and quaternion kernels with checked inertia. R0/T0 retain the old rotation and scheduler. Choose `--physics=K0` as the first startup option after closing the simulator for M0/R0 using the compiled SDK inverse. K1 is M1/R0. K3 to K5 are M2 with R3 to R5 for comparison only. Restart with no option to restore K2. The old explicit maths laboratory and F11 local overrides are isolated research paths. Earlier tables below describe H2.

PhysicsMath.h adapts named fields. PhysicsKernel.h uses Hamilton sandwich frame transforms in production. RigidBody.cpp computes GLM force and torque sums, velocity-first translation, body inertia and angular derivatives in doubles. The reference frame normalises on assignment. SDK storage, CG and attachment interfaces, force-generator inputs, contact geometry, assets and recordings retain their native types. This migration does not rewrite all simulator maths.

Validate the candidate inertia and inverse before changing either. Use scaled physical factorisation and finite, symmetry, triangle, conditioning and residual checks. Inspect warnings above 1e8, reject above 1e12. An invalid update keeps the previous pair and reports failure. An uninitialised rejected body does not integrate. Validate coupled changes via setMassProperties. This does not roll back unrelated configuration fields or repair nonfinite simulation states. K0 reproduces the defective inverse only with the original SDK. SDK-M1 changes M0. Tests retain historicalSDKInverse solely for archived comparisons.

## Backend selection and ownership

|Choice|Scope|
|---|---|
|M0|Production SDK arithmetic, including historical inverse behaviour|
|M1|Custom operations with checked simulator-owned inertia inversion|
|M2|M1 checks with GLM double arithmetic in particle integration, force and torque accumulation, frame changes, body derivatives, orientation and rate updates|

Launch an independent engineering process with `--math=M1` or `--math=M2` before a calibration command. Optional `--monitor-limits` comes first. Keep `--study-spin=N` after the maths argument for vehicle studies. The R0–R7 plans select the integrator per row. Use `--math-test` and `--matrix-probe` for seeded analytical checks. The F11 Rigid Body / Rotation selector scopes the override to an isolated laboratory, stops its timer and resets the body. It does not switch the live aircraft. No recording format change.

PhysicsMath.h converts named SDK entries, PhysicsKernel.h implements opt-in derivatives and records limit events. RigidBody.cpp keeps SDK storage and public types. Angles are radians, vectors act as columns, GLM matrix access is [column][row]. Active Hamilton q = (w,x,y,z) maps right/up/aft to world. Multiply body rate on the right. Reject invalid normalisation in the M2 update. Keep scalar-first constructor order separate from memory layout. Use basis tests and relative quaternions, never casts across the boundary.

Use the existing GLM 1.0.3 CMake target and its MIT option. Preserve the distributed copyright and permission notice. No forced SIMD, packing, quaternion order or handedness switches were introduced. Keep double precision in the kernel. Existing float asset data, some inertia producers, graphics, controls and replay precision remain explicit limitations.

## Numerical policy

Normalise by the largest absolute entry. General 3×3 systems use row-scaled partial pivoting. Inertia requires symmetry, Cholesky pivots and a positive semidefinite tr(I)/2 Id − I. Check its principal minors within the declared normalised tolerance. Estimate infinity condition by the product of matrix and inverse norms. Above 1e8 warn through Marginal, above 1e12 reject. Inspect both inverse products and the solve residual. Failure status is explicit, and zero-initialised output is invalid on failure. No identity substitution. The opt-in core rejects invalid inertia by exception before installing the new tensor. The isolated panel disables invalid setups. A safe user-facing recovery path is still needed for general activation.

The inverse is cached on each body when the inertia setter runs. It depends on tensor entries. A change in mass or CG alone does not author a new tensor. Mass-property and trim callers remain responsible for rebuilding it when physically required. Never reuse a body across process backend changes. JSON contact predictors and StructuralContact effective mass use the checked policy in M1/M2. Contact iteration, spring laws, tyre geometry, aerodynamic and nozzle producers, GPS, camera, replay, SDK reference frames and independent historical fixtures still have legacy operations. No global inverse replacement.

## Limits

ForceGenerator.cpp tests individual components against 8e8 N, then rescales the entire vector. The legacy const_cast may modify the source vector. RigidBody.cpp assigns 8e8 then overwrites it with 1e8. Its moment guard uses N m and rate guard uses rad/s. These thresholds share a number without a common physical dimension. See the protected evidence for L0–L3 comparisons. At 180 Hz a clipped moment delivers 555555.56 kg m²/s unless an experimental split restores a separate impulse. Keep commanded, delivered and withheld impulses distinct. Never disable production safeguards to improve conservation.

Use [4F-I](../next-stage/STAGE_4F_I_BRIEF.md) to resolve damping, scheduling and changing contact energy. Revisit unjustified clipping only after stable coupled response in [4F-J](../next-stage/STAGE_4F_J_BRIEF.md).
