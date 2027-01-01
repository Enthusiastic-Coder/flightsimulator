# Integration from parent interval to leaf

## 4F-K1 production integration

Profile K2 uses M2 with body derivative f = inverse(I) (T − omega cross I omega). R0 advances rate explicitly then orientation by normalising q + h q (0,omegaNew)/2. R3 uses four coupled rate and quaternion stages with a frozen body moment. Only the smooth held-input equations demonstrate fourth order. Gravity, aerodynamic, suspension, control and impact evaluation do not resample every stage. Frame transport and instantaneous kick timing matter. See [policy](PHYSICS_MATHEMATICS.md).

JSONRigidBody::onUpdate starts measurement and force accumulation. onUpdateHelper traverses an ordered map of generator frequencies. At each level `n=max(1,ceilf(rate*dt))`. Divide the incoming interval by n, push accumulated force and torque, evaluate that group's generators, recurse, then pop the saved wrench. Coarser forces therefore persist across children. Position, velocities and orientation advance in each child and are not rolled back. For one 150 Hz level, incoming 30, 60, 120 and 240 Hz give 5, 3, 2 and 1 subdivisions. Inspect nesting and float boundaries for actual counts.

onUpdateFinal applies end-list generators, captures the final requested aerodynamic branch and submits the world wrench, orientation, gravity, mass and duration to the interval observer. RigidBody::applyForce accumulates r×F with applied force. Include intrinsic torques separately. Body and world state toggling rotates both force and torque. Per leaf of duration h in RigidBody.cpp,

```text
setWorldFrame()
v1 = v0 + Fworld h / m
x1 = x0 + v1 h
setBodyFrame()
M = limited(Mbody)
ω1 = limited(ω0 + I⁻¹ (M − ω0 × (I ω0)) h)
q1 = normalize(q0 + q0 (0,ω1) h/2)
```

Particle::update is semi-implicit for translation. Rotation uses body rates and the full Euler gyroscopic term. The effective MAX_FORCE value is 1e8. Any absolute component strictly above it triggers normalization of the **entire** torque vector to magnitude 1e8 N m. A vector below the component thresholds can have a larger norm. Angular velocity has a separate analogous numeric bound. This branch leaves linear force intact. It acts on total torque and cannot be attributed to one contact by looking at a force arrow.

JSONRigidBody then records the audit residual and advances hydraulics for that leaf. Compare angular momentum using both boundary orientations. The finite quaternion update, moving application points and split force sampling imply discretization error even with exact body Euler balance. See [4F evidence](STRUCTURAL_CONTACT.md). A fixed graphics refresh is no guarantee of fixed integration.

## Stage 4F-A • 2026-12-31

The opt-in contact experiment runs after the force generators on each integration leaf. D and P remove the impact torque from the continuous cap calculation, then add it once to the Euler update. Translation already contains the same impulse divided by leaf duration. Speed safeguards still apply. The default retains combined limiting. Compare the body Euler equation and the rotated inertial momentum change separately.

## 4F-H rotation candidates

With body inertia I and rate w, f = inverse(I) (T − w × Iw). R0 uses w1 = w + h f and advances q by normalising q + h q (0,w1)/2. R1 uses old w for q. R2 and R3 integrate the coupled derivatives using explicit midpoint and classical RK4 with one frozen body torque. R4 solves u = w + h f(u)/2, sets w1 = 2u − w and normalises q + h q (0,u)/2. R6 uses the same midpoint rate with an exponential. R7 combines the old rate algorithm with an exponential. R5 advances world H by delivered world angular impulse, estimates midpoint orientation iteratively, then recovers body w from final q and H. All except R0 are diagnostic.

Of 354 custom versus GLM pairs, only the four Small trials exceeded 8.62e−14 rad final library separation. In five repeated kernel runs the median per-step times were about 34 ns for both R0 kernels and 114 vs 115 ns for the custom and GLM R4 kernels. A migration would not correct production energy drift. Keep the SDK unchanged pending independent review of scaled inversion.

Use F11 rotation laboratory independently of the vehicle. For reproducible offline runs see tests/RotationPlans.py and QtMain.cpp flags --rotation-plan, --rotation-glm, --rotation-cost and --rotation-bench. Only use --study-spin=N for isolated test processes. Do not replay these as historical BIN channels.

## H2 backend separation

See [physics mathematics](PHYSICS_MATHEMATICS.md). Select M independently of R. M2 preserves R0 derivative order. Use delivered wrench for integration error and requested minus delivered for clipping loss.
