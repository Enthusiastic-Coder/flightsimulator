# ENERGY AND MOMENTUM

## 4F-K3A experimental review

In the fixed-basis rig use average elastic force ΔU/Δx with analytic polynomial limits. Pair with midpoint velocity and displacement, unilateral damping and support work. At 180 Hz normal/severe drop residuals change from −448/−3343 J to below 2e−11 J. The instantaneous 40 mm replacement injects 286.52 J, separate from smooth support motion. Do not extend this closure to a changing aircraft manifold.

## Stage 4F-K3 review

Beyond normal travel L, additional potential is F(L) z + K z²/2 for z=max(0,d−L). The strut stays at U(L). Backward Euler loses energy even without damping. Do not classify that loss as heat. The 40 mm support jump inserts 286.649 J at its switch, versus +284.757 J net. R5 reduces peak world angular error to 2.71e−8 N m s for B3 350 t at 180 Hz. Neither validates whole-trajectory energy.

## 4F-K2 frozen and trajectory balances

At 180 Hz the paired contact update retained −448.017 J normal and −3342.713 J severe trajectory residuals. The support step introduced +286.649 J on its worst transition. The isolated discrete-gradient reference accounts for a change in geometry separately from physical support work. Keep that distinction in [K3](../next-stage/STAGE_4F_K3_BRIEF.md).

## 4F-K1 drift remains in production

The 150 Hz asymmetric 10 s control retains +0.0605912 J on 5.0225 J and 0.5564% peak relative angular momentum drift. R3 reduces those to about 2.1e-12 J and 3.26e-11 relative but changes impacts. Do not combine limiter deficit, contact work and free-body integration error.

[4F-J2](MECHANICAL_TRAVEL.md) reproduced L3 step 7610. Kinetic gain 318.831 kJ coincided with 1038.720 kJ bump release, beyond the entire physically available storage. The remaining frozen loss was 341.868 kJ.

Engineering evidence from VehicleWheelPhysicsStage4FC_20261231_151009_094. Historical file names in these notes are relative to that evidence set. See the [archive inventory](../calibration/ARCHIVE_INDEX.csv).

## EnergyAccounting

### Separating speed increase, body work and energy creation

All quantities below refer to the simulated Audi. The unpowered synthetic level coast is decisive. The fixture starts at 15 m/s, with wheel speeds matched, steering zero and no throttle. At 60 Hz after 9 s the reference reaches 15.029985 m/s. Chassis tangential work is +487.80 J, the model-implied wheel energy also increases, integrated tyre residual is +898.82 J, and the expanded estimate gains 0.6841 J/kg. Inter-update drive energy is zero. At 30, 120, 240 and 480 Hz the gains are +0.8617, +0.4818, +0.4818 and +0.2220 J/kg. The trend and the effective substep duplication at 120 and 240 implicate the explicit update. With model 5 these changes are -0.01274, -0.00574, -0.00575 and -0.00194 J/kg. Its 60 Hz result is -0.00935 J/kg and 14.99904 m/s. These supplementary cases are in AdditionalCases and ExtraAudi, separate from the regression executable.

For the 45 m/s, 15 s ring coast the conclusion depends on the question. The earlier body-only gain at 60 Hz does not imply a whole-system gain. At 30 Hz even the expanded budget shows a gain. Positive local residuals occur at all four reference rates.

| Outer Hz | Historical proxy J/kg | Expanded reference J/kg | Reference contact J | Coupled J/kg | Coupled contact J |
|---:|---:|---:|---:|---:|---:|
|30|2.108|0.335|660.3|-0.508|-88.0|
|60|1.049|-1.018|-1671.6|-0.509|-86.5|
|120|0.997|-1.239|-1945.5|-0.487|-85.9|
|240|0.986|-1.239|-1944.9|-0.487|-85.9|

At 60 Hz, 5,394 of 10,800 reference contact evaluations have positive discrete residual above 1e-8 J. Front left and right accumulate +6.10 and +4.67 kJ respectively. Rear left and right accumulate -6.19 and -6.24 kJ. These alternating transfers largely cancel. Summing only positive ticks would grossly overstate the net effect. The coupled model has zero positive residual ticks on all four ring coasts. This does not prove general energy conservation.

### Ledger

The historical proxy uses changes between emitted samples of half squared speed plus g times indicated height. The expanded ledger starts at initialisation. It adds body rotation (half omega dot I omega), gravity based on change in geocentric radius at constant g, spin and elastic storage. Use the system delta once per timestamp. Wheel rows repeat common body terms.

Spin energy = half mSpin u², where u = R omega is peripheral speed. Aircraft mSpin = authored inertia/R². For Audi, the change cap in SpringModel implies half spring mass. This is a model inference. A different actual wheel inertia would change the inferred work. The Audi linear spring estimate uses half k x² with separator compression. For aircraft modelled progressive springs the additional storage is k max(x - 0.8 stroke,0)³ / stroke. An active normal-load cap or damping breaks correspondence with an uncapped elastic spring.

For each force leaf, integrate chassis tangential work dt (Fx v + Fy side) at the force evaluation point, then add exact post-minus-pre spin energy and the explicit ideal-lock loss to form the signed contact residual. Positive means local generation under these assumptions. The change between a previous post-spin and a new pre-spin is kept separately as inter-update input. That term can include externally prescribed spin or unobserved gaps. Normal work is integrated separately from tangential work. Neither cumulative work nor friction losses are added again to stored energy. The full contact residual includes rolling and service-brake effects when inseparable. In particular, full braking in the legacy Audi has no faithful brake torque record.

Instantaneous patch estimates dt times [Fx (v-u) + Fy side] depend on which spin sample is used. For the reference 60 Hz ring coast, pre-spin integration gives +1768 J and post-spin gives +3037 J. Neither equals the discrete spin change because legacy wheel reaction is not conjugate to delivered force. For model 5 these values are -87.5 and -85.5 J, bracketing the discrete -86.5 J.

EnergyResiduals.unallocatedJ is expanded change minus contact residual and input, plus explicit lock heat. It includes suspension work and damping, unrecorded separator dynamics, missing contact intervals, aerodynamic work, propulsion, structural work and integration error as applicable. It is not a measure of integration error alone. Gravity is approximated as radial, and elapsed body and contact samples differ in phase. Surface motion work is zero in these stationary fixtures. The analytic moving-deck test uses relative velocity. Aircraft aero and engine projections are sampled, not fully integrated. No separate aircraft brake and rolling heat ledger, fully resolved unsprung kinetic energy or structural work integral was established. Do not infer full aircraft passivity from this budget.

## Stage 4F-A • 2026-12-31

For frozen relative point velocities u and impulses J use Jᵀu + ½JᵀKJ including cross terms. Separate prescribed surface work from relative work. Isolated passive screens passed. Penetration bias can inject energy. Positive impulses alone do not establish passivity. The full bounce still lacks independent separator, wheel, heat and propulsion work closure.

At 46.15 s the original world angular increment differed from the raw integral by 18.323 MN m s and from the limited integral by 271.42 N m s. Check delivered response as well as predicted closure. D closed positive stops to numerical precision with remaining continuous torque limiting and finite inertial-frame residual. See DeliveredResponse.csv and IntervalBalance.csv in the [new evidence](../SESSION_HANDOVER.md).

## Stage 4F-D wheel results

For signed axle impulse b subtracted from wheel momentum, heat = b(ωbefore + ωafter)/2. The hold reaction at rest removes no energy. For a patch impulse J use J·u + ½ JᵀKJ including spin and cross terms. Remove the held part from the spin quadratic. F/G update relative velocity after each contact. At 60 Hz G gave −0.02393 J of coast exchange and −0.00935 J/kg total. The system residual was −17.13 J on that coast and +352 J on the 16 s ring stop. These include work from other subsystems. Do not classify the residual as tyre heat or claim complete closure. See EnergyAccounting.md in the new evidence.

## 4F-E impulse accounting

For simultaneous patch and brake impulses, use relative rigid velocity before and after the entire tangential solve. Midpoint work per channel is J·(v*+v⁺)/2 − (RJx+b)(ω*+ω⁺)/2. Summing gives the complete change in free rigid and spin kinetic energy minus support work ΣJ·v_surface, including cross-wheel terms. The brake part alone can have ambiguous sign at capture. At the implicit endpoint bω⁺ ≥ 0 and traction opposes slip in the converged model. Do not report signed midpoint allocation as calorimetry.

At static hold the physical slip work vanishes. Splitting external acceleration from constraint application creates equal and opposite finite-step kinetic excursions. These are visible in the impulse ledger. Avoid interpreting a negative free-step correction as heat. Whole-vehicle closure still requires spring, separator, normal damping, structural stops, propulsion and torque clipping to be reconciled at common times.

## Stage 4F-L • coast evidence

The 30 m coast at 38 m/s loses about 11.0 kJ by exit at 60 Hz. Measured change minus approximate signed work leaves +5.8 kJ, falling to about +1.0 kJ at 480 Hz. Include wheel spin, spring and bottom-stop storage. Endpoint work and projected spring travel are approximate. Do not interpret dissipative net energy as proof of impact passivity.

## 4F-D2 energy scope

Check ΔE = J·u + JᵀKJ/2 including spin and multiple patches, with separate brake heat. The frozen contact tests close. The rigid carrier still requires explicit angular reaction for spin changes. Do not infer whole-car conservation from isolated patch passivity. Retain F2_100's roughly 430 kJ discrepancy and the positive production coast control.

## 4F-F impulse ledger

Separate the mean-velocity impulse work against moving support from wheel heat and sliding. The frozen quadratic check passes while geometric switching and split integration can still gain or lose energy. See [contact architecture](CONTACT_ARCHITECTURE.md).

## 4F-G • brake work

With signed removed angular impulse b, IΔω = Tdrive h − b − R Jx. Brake heat uses endpoint-average spin under the corresponding operation. Do not multiply nominal command by vehicle speed. Compare tyre work, heat and gravity separately. No positive frozen net gain observed. Partial trajectory residual and the missing body spin reaction still preclude whole-system closure.

## 4F-H rotational residual

Use R1 I w1 − R0 I w0 minus received world angular impulse with R here denoting body-to-world rotation at each endpoint. Separate raw minus received impulse. I Δw alone is a body-coordinate change. Compare Δ(½ w·Iw) with torque work in the same basis. Do not count changes under external torque as free drift.

## H2 limiter accounting

For fixed state compare raw and delivered J. A principal-axis impulse changes energy by w·J + J·inverse(I)J/2. Clipping a decelerating impulse can leave more energy than the requested result. Compare raw and applied reactions before diagnosing an integrator defect.


## Stage 4F-I update

See [discrete suspension work](SUSPENSION_TIMING.md). Compare both ends of a leaf at consistent geometry before assigning an energy residual.

## Stage 4F-J review

Impact energy requires cross terms through the total generalized kick and relative support velocity. At L3 step 7610 the kinetic gain of 319 kJ includes release of about 1.04 MJ in bump storage alone. ContactClosure.csv separates brake, friction and damping terms. The wheel depth exceeds physical travel. Frozen kinetic closure does not establish whole-trajectory passivity.
