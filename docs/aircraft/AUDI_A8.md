# Audi A8

AudiA8RigidBody.cpp authors track 1.60368 m, wheelbase 2.85314 m from z −1.489 and +1.36414, radius .35577 m and driver eye (−.38,1.20,.09) m. See [mass](../physics/MASS_CG_INERTIA.md) for 1833.5 kg reference. Spring length/equilibrium/minimum are .26/.20/.10 m. Front channel 510 kg, spring mass 358 kg and damping setting twice 8000. Use actual contact station settings. DriveControls changes rim speed with keyboard or mouse, with no complete powertrain or finite brake torque. See [controls](../systems/INPUT_AND_MOUSE_CONTROLS.md) and [wheel equations and F11](../physics/WHEEL_AND_SUSPENSION.md). Future racing validation starts with this platform after contact defects are addressed.

Engineering evidence from VehicleWheelPhysicsStage4FC_20261231_151009_094. Historical file names in these notes are relative to that evidence set. See the [archive inventory](../calibration/ARCHIVE_INDEX.csv).

## RootCauseAnalysis

### Three independent mechanisms

1. The large 240 Hz braking error follows the fixture's repeated switch action. AudiA8RigidBody::applyBrakes calls clearDriveInput, which zeros both steering angles. The driver sets steering at the end of the force pass. With one substep the next repeated switch clears it before it can act. At 120 Hz the second leaf still sees the driver angle. Both frequencies use a 1/240 s leaf. A single switch action removes the anomalous separation. See BrakeEntry.csv at 2.0041667 s. Left-front side speed is +0.02066 versus -0.01378 m/s and lateral force is -1196 versus -320 N after identical first brake samples.
2. Independent clipping permits simultaneous full longitudinal and lateral forces. The legacy rotation increment and the actual road force are also not equal and opposite wheel impulses. These two defects survive the switch correction. The unpowered, straight level coast gains translational and estimated mechanical energy even with zero steering. The combined candidate removes positive discrete tyre residuals in this test but increases stopping distance and misses the full-braking path target.
3. The aircraft low-speed lateral law is continuous through zero. It has no static lateral support at zero velocity. A small downhill slip is required to make uphill friction. The measured steady magnitude follows the inverse law even when the tyre has ample remaining capacity. This is independent of the Audi switch timing. Harrier structural contact needs separate treatment.

No evidence supports changing airframe calibration, steering sensitivity, damping, terrain or structural impulses to suppress these effects.

## AircraftGroundHandling

### Why parking creeps

For a uniform bank b, a tyre-only static reaction requires |tan b| <= mu. This is necessary but not sufficient. Brake torque, which assemblies are braked, available normal load and combined grip matter. The production aircraft lateral law requests -mu N tanh(5 vSide / max(2, |vForward|)). Thus for a low-speed, nearly pure cross-slope with no capacity sharing the predicted slip magnitude is 0.4 atanh(|tan b|/mu) m/s. At zero velocity the law gives no holding force. Static equilibrium within the friction disk does not by itself create static friction. No position clamp was added.

| Banked parking at 60 Hz | Weighted mu | Predicted m/s | Weighted side m/s | Body speed m/s | Radial shift m |
|---|---:|---:|---:|---:|---:|
|SR22|0.68|0.11495|0.11539|0.11357|-2.500|
|A320|0.72|0.10824|0.10832|0.10801|-2.408|
|A380|0.74|0.10517|0.10131|0.10330|-2.352|
|Harrier|0.365|0.23134|0.24406|0.23379|-5.357|

Weighted speeds use samples from 10 s until the end of the 22 s park. Mixed caster, slope variation, body motion and grip sharing limit this approximation. The first three show no structural events or saturated contact on this park. The A320 stays at 0.10800 to 0.10801 m/s from 30 through 240 Hz. At a separate 10 degree pure lateral grade the SR22, A320 and A380 load-weighted magnitudes are 0.10622, 0.09946 and 0.09782 m/s versus estimates 0.10615, 0.09999 and 0.09718. This supports tyre regularisation as the principal cause. The Harrier has 223 structural observations and 8.88 kN s summed absolute impulse on the bank. Its result cannot isolate tyre behaviour.

For the Audi, the unsaturated projected-frame lateral law cancels speed over a horizon h. The approximate steady slip is g h tan(b). With 8 ms this predicts 0.01492 m/s and model 5 measures 0.01495 m/s at 60 Hz. This is a related velocity-dependent mechanism with a different equation. The original Audi body speed was 0.0102 m/s. At 20 degrees the required ratio 0.364 exceeds the configured 0.268. Around 10 m/s after 12 s on the longitudinal grade is consistent with gravity overcoming grip. Requiring stationary hold there would be physically incorrect.

### Limits and coverage

StaticParking covers the registered grade sweep at 60 Hz and the authored bank at four rates. AdditionalCases contains release, progressive/service and parking requests for all signs and combined gradients over six seconds, plus steering reversal and additional coasts. An aircraft service request of 0.45 can be modified downstream by the production allocator. Check actual Wheels.brake. In particular a zero-speed service request does not prove that a brake was torque-limited. The supplementary level-ground 300,000 kg A380 takeoff first clears at 22.65 s. Full rollout from 77 m/s reaches the existing stop criterion at 28.3 s, partial at 30.92 s. These are isolated LabFC ground-calibration references.

Primary ring masses were Audi 1833.5, SR22 1400, A320 42800, A380 276800 and Harrier 8000 kg. The ground batch separately exercises A320 42800/55000/62500, A380 350000/400000/500000 and SR22 1250/1400/1600 with park, takeoff, rollout and partial braking. Taxi, wet and split, drop, spin-up, touch and steering cases use selected configurations. Existing Harrier Stage 9 scenarios cover vertical landing. These are not every mass crossed with every surface, intervention and rate.

Use EventInventory to isolate non-wheel force observations and torque limiter events. For example the A320 full-brake 60 Hz case includes the right engine pod at 3.667 s. Harrier lower rear body contact is frequent. Force magnitudes integrated over leaves indicate interference, not dissipated energy. No structural replacement or suppression has been applied.

### SR22 longitudinal stress failures

Four primary SR22 grades hit the existing screen at positive 15 and 20 degrees longitudinal and combined. Eight additional service and parking cases hit it as well. In the +15 degree longitudinal case the measured nose load first falls below 1 N at 0.417 s. The aircraft rotates through the approximate gravity-over-main-support boundary at 0.717 s and pitch reaches -88.99 degrees at 2.70 s. At +10 degrees the nose also unloads briefly but the same threshold is not crossed. SR22SupportTransition estimates this angle as atan2(main aft distance from CG, CG height above loaded main patch) using the nominal CG and observed main compression. This is a geometric indicator, not a dynamic proof. The sudden grade initialisation, suspension transient and changing support distribution require a separate slow-entry check. These cases cannot be classified as ordinary parking creep or a verified real-world tipping boundary.

## Stage 4F-D wheel results

Production remains unchanged. Diagnostic G completes the unpowered 60 Hz coast at 14.998774 m/s, with no positive patch updates. The 54 m/s lap passes 0.30 m RMS. Full circular braking loses the line and fails convergence. Report signed torque and cumulative heat using Dynamics.csv. Treat its inertia and brake bias as provisional. The 58/42 split lost directional stability even on the flat. The isolated 65/35 image restored a straight flat stop but failed on the bank. The open-loop reverse drive can exceed 1000 rad/s and has no validated motor-speed limit. See [model description](../physics/WHEEL_AND_SUSPENSION.md).

## 4F-E parking evidence

Sufficiently restrained analytical wheels hold at 15° with μ = tan 15°. The experimental full vehicle with the finite 58/42 split moves at 14° under a combination of front grip saturation and rear torque saturation. Retain the existing calibration pending [4F-D2](../next-stage/STAGE_4F_D2_BRIEF.md).

## Heathrow proving ground • 4F-L

[Operating guide](../gameplay/VEHICLE_PROVING_GROUND.md). The frame, mass, CG, drive input, inertia and authored contact locations are shared. The optional response uses oriented wheel rays, a bounded diagnostic tyre reaction and eight diagnostic body probes. Keep ordinary braking and tyre calibration independent. Never fit real-world limits from the loop threshold.

## Joint contact tests

Proving mode 11 supports the original loop. Preserve the 10 m overlap and 48 m/s guard. See [4F-F](../physics/CONTACT_ARCHITECTURE.md).

## 4F-G • ABS study

Open F11 Ground Physics → Audi brake study and select B6 or B7 plus a distribution. The historical bypass ignores experimental modulation. Use 65% front, 1.6 kg m² and 20 m/s on Level or Banked CW, then compare ABS off, four channels, axle pairs and Bank reserve. Use a fresh managed folder and scrub the finished CSV. Production I, M, B and Shift+B are unchanged. See [results](../SESSION_HANDOVER.md).
