# WHEEL AND SUSPENSION

## Stage 4F-K3 review

The 40 SR22 fitted 180 Hz controls at 0, 12, 13, 14 and 15 degrees retained positive nose loads but reached the 48-pass ceiling. The four-wheel paired rig passes parking and still exhausts on drops. Do not transfer its result to the SR22.

## 4F-K2 parking qualification

The dedicated fitted SR22 test passed the 40 upright comparisons at 180 Hz with minimum sampled nose force 355.89 N. Each case still exhausted the 48-pass static constraint limit between 1481 and 2828 times. No ongoing positional correction is used. Withhold spawn adoption. The 128-pass joint rig and the prescribed-load static solver are different systems. See [timing](SUSPENSION_TIMING.md).

Engineering evidence from VehicleWheelPhysicsStage4FC_20261231_151009_094. Historical file names in these notes are relative to that evidence set. See the [archive inventory](../calibration/ARCHIVE_INDEX.csv).

## WheelPhysicsAudit

### Ownership and data paths

The entry point is the simulator's existing runtime flow fixture. RuntimeCircle establishes initial orientation, position, velocity and wheel speeds once, then advances weather and invokes the normal before, update and after hooks. No later position, yaw, speed or attitude constraint is applied. GroundExperiment supplies driver inputs and controlled analytical surfaces. The calibrated aircraft use spring request channels. Conventional and vectored Harrier references retain existing nozzle control.

The Audi legacy force path runs from JSONRigidBody through SpringForceGenerator, SpringModel::update, applyConstraints, applyGroundForce, onApplySteeringForce and the attachment force and arm. The support comes from the separator and spring calculation. The load divided by the gravity component acts as an effective translational mass. Per-axis velocity cancellation uses the leaf interval. Legacy rotation tracks longitudinal vehicle velocity with a limit derived from the load and spring mass. Turning can leave the slip basis inconsistent with the force basis. Neutral, powered and full brake paths have different force logic. DriveControls runs at the end of the leaf. The throttle and progressive brake change peripheral velocity directly. The latter approaches zero at up to 6 m/s per second. The full-brake flag preserves a road-speed drag request even though the spin update can continue to track road speed. No physically authored Audi axle torque or independent polar inertia could be established.

WheelSpringForceGenerator and SpringModel::updateAircraftContact use a compressed patch and relative patch velocity for the calibrated aircraft. AircraftWheel::resolveTyre subdivides to at most 1/240 second, uses authored group inertia, pressure and brake limits, rolling resistance and a slip curve. It caps the vector norm then further limits longitudinal grip against the speed-matching impulse. Existing anti-skid logic remains intact. Near zero, brake capacity can hold spin but finite lateral support needs finite slip.

The two implementations share the contact and rigid-body infrastructure. Treating the models as interchangeable would miss the distinct sources of creep and spin energy. Direct inputs, physical application points, scheduling, integrator, floor and suspension parameters, mass, coefficients and controllers remain unchanged in normal use.

### New code

- WheelStudy.h contains the basis, regularised slip diagnostics, test-only modes and optional observation hook. The reference is the per-thread default. WheelLedger::end releases it at scenario boundaries.
- SpringForceGenerator.cpp subtracts surface velocity only inside projected-frame trials. SpringModel.cpp instruments pre and post spin and routes isolated Audi experiments. The production force paths retain their existing equations.
- AerodynamicDiagnosticsWindow.cpp adds a wheel selector and grip plot to the existing F11 view. QtMain.cpp, CMakeLists.txt, tests/TyreTest.inl and tests/WheelBalance.cpp register and exercise the analytic tests.
- tests/RuntimeFlowSmoke.h, tests/RuntimeCircle.inl and tests/WheelLedger.h connect the extra fixtures and output streams. The original circular command remains the historical control.
- Source.patch covers tracked changes and new test and header files. Methods contains the local analysis, capture and packaging scripts. The supplemental LabFC build changes test setup in isolated copies only. See fcext.py for the exact substitutions.

## CoordinateFrameAudit

Vehicle +X points right, +Y up, -Z forward. Compute point velocity in a common frame as CG velocity plus angular velocity crossed with the CG-to-point arm. Subtract the surface velocity once. Rotate the sampled upward normal into body axes. Reject its component from the steered forward direction, normalise, then form right as forward cross normal. The diagnostic signs use positive wheel peripheral speed in forward rolling. The stored legacy velocity has the opposite sign.

The calibrated aircraft use the compressed contact point and subtract the surface velocity. The Audi uses the attachment velocity and moment arm even though terrain is queried at a different location. Its old path adds the height-data velocity, which makes no difference on a stationary surface. Candidate frames subtract it. This change alone does not validate a translating or rotating platform. The model still resolves suspension geometry at another location. A zero or degenerate frame in the basis test is flagged and candidate tangential capacity is suppressed. Rotation tests compare equivalent moving frames including an angular arm at nine orientations within 1e-9. They test algebra only. No moving carrier was simulated.

Slip ratio = (u - v) / max(0.25, |v|, |u|). Diagnostic lateral angle = atan2(side, max(0.25, |v|)). SI speeds use m/s. These finite diagnostics remain defined around reversal. They do not replace the production aircraft denominator of at least 2 m/s.

The authored central strip uses a 10.76923 degree bank. The inward component of support supplies radial acceleration. On the ideal bank, N/m = g cos(b) + v² sin(b)/r and required along-bank acceleration = v² cos(b)/r - g sin(b). The friction-free design speed is sqrt(r g tan(b)). References contains independent mass-point checks and the authored geometry. SurfaceFinal.csv tests the existing mesh. TurnBalance.csv uses first sampled body roll as a proxy, so its design estimate differs slightly. Body roll, per-wheel normals, suspension, contact radii, atmosphere and actual input produce finite-vehicle differences.

## CombinedGripAnalysis

The Audi dry coefficient is tan(15 degrees) = 0.267949. Each independent component may reach that coefficient times support, yielding a norm up to sqrt(2) of capacity. At 60 Hz in the reference ring coast, 10,582 of 10,800 wheel samples exceed 1.001. Same-leaf forces and loads are projected in one frame. The disk scales both components by min(1, capacity / norm). Aircraft already use a similar disk followed by a longitudinal impulse limit.

The frame-only candidate retains the combined overrun. Disk alone brings peak use close to 1 and single-press RMS at 240 Hz to 0.054 m. Its 60 Hz ring coast still has 5,396 positive contact updates. The frame-plus-disk model even gains about 7.25 J/kg in that coast. Limiting the force magnitude alone cannot establish passivity. For isolated candidate 5, tangential longitudinal impulse before clipping is (u - v)/(1/spinMass + 1/loadMass). Spin changes by minus delivered impulse divided by spinMass. This closes the missing reaction term in the free-wheel update. The latched full brake is an ideal constraint and requires more development.

## BrakingTimestepAnalysis

### Same manoeuvre, same ten-second observation window

Initial speed 20 m/s, brake at 2 s. The driver requests atan(2.85314 / radius) or about 0.099 degrees. The release-independent input switch variant applies the same persistent brake once. Controller and forces are unchanged. The outer integration rates 30, 60, 120 and 240 Hz produce 5, 3, 2 and 1 force leaves respectively. Thus steering after the first braking frame is available for approximately 4/5, 2/3, 1/2 and 0/1 leaves under repeated clearing.

| Hz | Repeated radial RMS m | Once RMS m | Once distance m | Coupled once RMS m | Coupled distance m |
|---:|---:|---:|---:|---:|---:|
|30|0.06848|0.05429|77.292|0.28656|103.580|
|60|0.11126|0.05157|77.287|0.28575|103.578|
|120|0.06736|0.04973|77.261|0.28489|103.576|
|240|1.04127|0.04975|77.261|0.28474|103.576|

BrakeComparison interpolates from 2 s to the first 0.5 m/s crossing in sampled speed. Spread (range divided by minimum) is 1.60% before, 0.040% with the corrected switch and under 0.004% for coupled braking. Later switch trials run to 16 s to include slower stops. CaseResults uses the entire recorded duration and coarser first-sample distances. For matched comparisons use BrakeComparison. Blank distances indicate no crossing.

The model-0 240 Hz ledger records 6,916 wheel samples spinning during braking above 1 m/s and none locked by the 0.05 m/s peripheral threshold. The coupled single-press run records 9,618 locked and none spinning in that window. Its ideal lock absorbs initial spin energy immediately. This is a limiting comparator with no torque rise or release model. It cannot support production brake calibration. The single-switch protocol is accepted as a test correction. Ordinary driving inputs and the historical repeated-reset case remain available unchanged.

## CircularRunwayValidation

The mesh, local origin, faceting and contact normals remain from Stage 4F-B. The analytic centre band is 10.769 degrees with design speed 55.5903 m/s. The reference fixture radius is 1656.582 m. References contains the analytic force balance. Actual body roll and the wheel-specific interpolated normals vary during a lap.

| 54 m/s central | CW RMS m | CCW RMS m | Peak grip ratio | Speed RMS CW m/s |
|---|---:|---:|---:|---:|
| Legacy |0.1458|0.1454|1.4142|0.1324|
| Disk only |0.1456|0.1454|1.0000|0.0759|
| Coupled |0.2197|0.2196|1.0000|0.0058|

Both directions meet the 0.30 m geometric screen. The separate 395 s extension completed 2.05 revolutions in each direction. RMS was 0.1478/0.1476 m for reference and 0.2273/0.2271 m for coupled. The speed loop is proportional. Steering uses the nominal wheelbase over radius plus radial displacement and radial velocity feedback, clamped to four degrees. These trajectories assess the tyre law with a scripted driver. They are not evidence of passive stability. Separate coasts have no drive. Steering reversal for two seconds produced peak offsets of 3.709 and 3.280 m respectively.

The 72 additional coupled arcs use lanes 2/6/10, both signs and speeds 5, 10, 20, 30, 40, 45, 50, 54, 55.59, 60, 65 and 70 m/s. They are 15 s screens. The 65 runs reaching the time horizon are labelled incomplete laps. Seven hit the unchanged screen. These were lane 2 positive 65/70, lane 2 negative 55.59/70 and lane 6 negative 60/65/70. The 85 m fixture screen does not guarantee the vehicle stayed on the authored surface up to termination. A failure can involve leaving the mesh, finite suspension response or the steering loop. It does not by itself prove an impossible banked turn.

FinalCircularCases separately covers the original lap, fixed and released controls, partial, wet, wind and gust variants, acceleration and contact tests. The radial radius column does not describe longitudinal travel on synthetic planes. Use offset in StaticParking or longitudinal speed on those planes.

## OperatingGuide

### Interactive simulator

Open F11, choose Ground Physics, select the vehicle and lane in the circular study, and use the existing placement control in a disposable run. Enable Live wheel vectors to reveal the body-front panel. Choose an assembly in Grip circle. Read the plotted point as delivered force divided by capacity, with forward up and right to the right. The circumference is unit capacity. A red point beyond the circumference identifies a combined overload. Unloaded wheels have no normalised dot. The existing table gives wheel state. Disable the view when finished.

The new readout uses the latest available wheel speed. Positive proxy is a prompt to examine the recorded leaf history. It is not a live thermodynamic verdict. The view is a diagnostic diagram, not a scaled 3D patch overlay. Unavailable historical contact data cannot be recovered from BIN poses. No experimental tyre model is selected by the view.

### Evidence explorer

Extract the archive and open WheelExplorer.html locally. No server or external dependencies are required. Choose vehicle, scenario, frequency and wheel. Compare fullBrake_0 and fullBrake_6, then fullBrake_11, and compare coast_0 with coast_5. Look at side velocity under park. Read BrakeComparison for the aligned ten-second values. Supplementary trials are tabulated separately.

### Reproduction

Use a fresh directory per run. From a configured build tree use FlightSimulator.exe --tyre-test and WheelBalanceTests.exe. For the primary GUI study invoke FlightSimulator.exe --runtime-flow-test OUTPUT --circle Audi --heathrow --circle-run --tyre-study. Use SR22, A320, A380 and Harrier in place of Audi. Add --reverse-order for the Audi model order check. Remove --tyre-study for the historical suite including recordings. Substitute --bench for the paused timing sequence. The simulator must have its Qt runtime and normal installed data. Use the original production executable for historical comparisons. LabFC is a separate investigation build described in Methods/fcext.py. No SDK changes or recording migration are required.

## Circular geometry and the 4F-C comparison

4F-B aligned terrain lookup with mesh-local coordinates, containment and triangle diagonal, corrected contact normals and welded closure. CircularRunwayRigidBody.cpp and CircularSurface.h are the geometry controls. Approximate radii 1576 to 1735 m, 13 strips from 1.54° to 20°. Central lane 6 is near 1656.582 m, 10.769° and 55.5903 m/s design speed from v²/r = g tan(bank). At 54 m/s clockwise the screen stop at .592 lap became 1.066 laps with .146 m radial RMS. Reverse RMS .145 m. The orientation peak fell from .461° to .0000053°. Grip and parked support remained open.

|4F-C matched metric|Reference|Model 5|
|---|---:|---:|
|60 Hz level coast J/kg|+.684|−.009|
|Peak combined grip|141.42%|100%|
|60 Hz ring positive contact updates|5394|0|
|240 Hz single-press braking radial RMS m|.050|.285|

### Reconstruct the six IDs

Read WheelStudy.h and SpringModel.cpp with [outcomes](../calibration/REJECTED_CANDIDATES.md). Let v,w be patch forward and lateral speed, u wheel rim speed, C=μN, m=N/g, ms=.5 × spring mass (estimated I=ms R²). Clip each component to ±C for the independent limit. Radial projection multiplies by C/max(C,|F|) at positive capacity.

- 0 retains the original frame and road-speed spin tracking with separately capped forces. A square corner admits √2 C.
- 1 projects the frame. With h=dt, Fx=clip(m(u−v)/h), Fy=clip(−mw/h). Under lock substitute −v for u−v. Spin follows u−clip(u−v, ±dt C/ms).
- 2 applies the disk to the legacy response. 3 applies it to 1. Neither fixes the energy exchange by itself.
- 4 uses 3 with h=max(dt,.008 s). Residual positive work remains.
- 5 uses the same lateral horizon. Before disk projection free Fx=(u−v)/[dt(1/ms+1/m)]. Update u by −dt Fx/ms using delivered force. Ideal lock sets u to zero, counts .5 ms u² energy and requests bounded longitudinal force. No calibrated torque ramp. The support mass ignores other simultaneous contacts.

AircraftWheelContact.h uses Fy=−μN tanh(5 vSide/max(2,abs(vForward))) before combined limits. At rest it gives zero. A required lateral reaction therefore demands finite creep. Compare [measured speeds and exceptions](../aircraft/AUDI_A8.md). See [4F-D](../next-stage/STAGE_4F_D_BRIEF.md) and [4F-E](../next-stage/STAGE_4F_E_BRIEF.md).

In AudiA8RigidBody.cpp applyBrakes calls clearDriveInput. Repeating the switch each parent frame clears steering before the first leaf. At 240 Hz that is the only leaf. Run fullBrake_0 for historical reproduction and fullBrake_6 for the matched single switch at 2 s. Compare the first 10 s before looking at extended stopping distance. Use fullBrake_11 for the coupled single-switch control.

## Stage 4F-D wheel results

[WheelDynamics.h](../../WheelDynamics.h) defines a scoped Audi calibration separate from WheelStudy 0–5 and the structural policies. Positive spin rolls forward. For a CG-relative arm r, steered tangent t and a = r × t, K = 1/m + aᵀIbody⁻¹a + R²/Iwheel. Each patch receives a disk-limited impulse with the opposite axle angular impulse. C uses a normal-load proxy, D uses the tensor, E projects the disk, F updates sequential velocities in four slices and G also accounts for brake holding torque. Steering and contact-relative velocity use projected terrain tangents at the separator proxy. Normal support retains the attachment response.

Experimental spin inertia is 2 kg m² per wheel. The brake scale is 0.25 mgR with 29% per front and 21% per rear. These are sensitivity parameters. The brake angular impulse is bounded by both available angular momentum and requested torque times elapsed time. G uses remaining capacity to oppose patch torque at rest. A drive reaction on the chassis and unsprung tangential dynamics are omitted. No new rolling resistance or anti-skid is imposed. Aircraft keep their own contact law. Read the [current handover](../SESSION_HANDOVER.md) for evidence.

## 4F-E static support experiment

StaticSupport.h runs only under --static-study in the circular runtime harness. Each leaf first assembles gravity, prescribed normal reactions and other loads. Solve contact blocks using the current response of all other wheels. Eliminate the signed axle brake impulse b by clipping Iω* − R Jx to ±h Tmax. Invert the two-axis mass response with an added nonnegative diagonal multiplier chosen so |J| ≤ μNh. The free-spin branch adds R²/I. Rolling means Vt − Rω = 0, allowing nonzero chassis speed. Rebuild contact impulses every leaf. Keep spin per SpringModel, without a latch or a velocity override. Wheel-only solutions do not establish suspension or structural equilibrium.

The runtime laboratory prescribes the brake demand and excludes rolling resistance, anti-skid pressure dynamics and drivetrain inputs from the tangent solve. Do not use it as a replacement for the complete production model. The [braking follow-up](../next-stage/STAGE_4F_D2_BRIEF.md) precedes joint compliance.

## Stage 4F-L • inverted road

Only the placed Audi uses the proving ribbon. Transform the body suspension axis into the facility frame, reject back faces and unreachable gaps, and compute axis travel after radius correction. Apply compressive spring, extra stop and velocity response at the patch. Combined tangential reaction is capped by the existing coefficient times positive load. Eight authored body points use separate penalties. Neither the rim inertia proxy nor this normal response is an accepted replacement for the production tyre.

## 4F-D2 wheel reference

On the experimental path u = v_long − Rω. Forward spin positive. I Δω = drive impulse − signed brake impulse − R Jx. Brake impulse is bounded by demand times interval and arrests spin at zero with residual holding capacity. B4/B5 distribute by remaining longitudinal capacity with a 40 ms filter. B6 is a fixed nominal comparison, B7 couples a static disk and finite brake. The old loop used half spring mass, equivalent to 595 kg rotating. Do not add this to body mass. See [results](../next-stage/STAGE_4F_D2_BRIEF.md).

## Experimental joint normal

See [4F-F](CONTACT_ARCHITECTURE.md) for end-depth and finite spin response. The rig uses 160 mm stop onset and 28 MN/m² quadratic coefficient. These are fixture assumptions. Aircraft use separate authored channels.

## 4F-G • wheel sensing and pressure

AntiLock.h reads signed omega and local tangents on the existing finite-torque study. The pre-solve measured signal and solved wheel rim are separate. E1–E5 select allocation, C0–C2 select modulation. The 100 Hz nominal controller samples at the first eligible simulation leaf. Rise 6/s and release 20/s are provisional normalized rates. The 4% release threshold is a lock warning on a saturated constraint model, not measured rubber performance. See [study](../next-stage/STAGE_4F_G_BRIEF.md).


## Stage 4F-I update

See the [spring equations and timing experiments](SUSPENSION_TIMING.md).
