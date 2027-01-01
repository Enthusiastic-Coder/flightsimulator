# 4F-D2 • Brake distribution, wheel locking and directional stability

Scheduled after [4F-E](STAGE_4F_E_BRIEF.md) and before [4F-F](STAGE_4F_F_BRIEF.md). Original planning criteria retained below. Results follow at the end. Preserve service brakes, production tyres, steering, torque guards, suspension, circular geometry and the diagnostic [4F-D](STAGE_4F_D_BRIEF.md) controls.

## Evidence to reproduce

Read VehicleWheelDynamicsStage4FD_20261231_191200_835_Review.zip directly. In BiasStudy.csv filter method G, loadTransfer 1 and demand 1. Each front fraction has 16 matched rows. Maximum absolute yaw and front near-lock event counts are as follows.

| Front | Max degrees | Front events |
|---|---:|---:|
| 50% | 230.587 | 16 |
| 58% | 184.691 | 16 |
| 62% | 0.0050689 | 0 |
| 65% | 0.00510588 | 0 |
| 68% | 0.00515753 | 0 |
| 72% | 0.00220269 | 16 |

The 72% result includes front lock despite its small rotation. Pooling method F changes the final maximum to 0.00265°. Investigate 62–68% without adopting a calibration. Assess lateral control and axle lock sequence under both signs of perturbation.

YawStability.csv at 60 Hz gives planeBrake_100 integrals +177.2483° for Final (58%) and −0.01253° for Bias65. FullBrake on the ring (fullBrake_G) gives +256.9628° and +196.3556°. Integrated body yaw rate is a rotation indicator. Obtain inertial heading separately. Reverse drive reached about 1,038 rad/s under the unconstrained test motor. Require a separately justified drivetrain power, torque and speed envelope.

## Physical reference

Central radius 1,656.58 m, bank β ≈ 10.769°, μ = tan 15° ≈ 0.267949, entry v₀ ≈ 19.9695 m/s. The supplied flat and banked planning estimates are 75.83 and 103.05 m. Direct evaluation at g = 9.80665 m/s² yields about 75.88 and 103.12 m. Record measured gravity, speed, bank and stopping threshold to resolve the small difference. For constant radius, normal acceleration is g cos β + v² sin β/r. Lateral support consumes g sin β − v² cos β/r. Integrate v dv divided by the remaining longitudinal acceleration √((μ N/m)² − a_side²) from zero to v₀. Flag infeasible paths before ranking. A historical crossing at 0.5 m/s differs from a zero-speed stop.

Reproduce corrected single activation, both travel directions, perturbations, speeds, brake ramps, release and partial commands. Track dynamic normal transfer, each spin and lock, available longitudinal force, lateral steering demand, yaw moments, grip, work and saturation. Compare actual independent leaf schedules and contact order. Preserve the 0.20 m radial RMS and 2% stopping-distance spread screens as historical targets. Determine whether lane tracking remains feasible under the available friction before proposing any new criterion. Do not mask saturation with artificial yaw, pose changes or an unrequested controller.

## After the proving ground investigation

4F-L precedes this work. Start with the facility disabled. Preserve all 4F-D2 historical targets. Keep 4F-L contact, initial wheel speeds and ramp fixtures out of the ordinary brake-distribution validation.

## Offline inputs

Use [managed storage](../calibration/STORAGE_MANAGEMENT.md) and the [pinned catalog](../../tools/offline_baselines.json). Compare 4F-D BiasStudy, YawStability, BrakeTorque and saved Audi hashes, 4F-B geometry and braking, 4F-C energy and 4F-E bank margins. Use cached 4F-L loop controls, local Full releases through 4F-E for raw detail. Whole 4F-L and uncached footage require the Toshiba. Scope future runs to the available budget and report missing comparisons.

## Recorded outcome on 2027-01-01

See [handover](../SESSION_HANDOVER.md) for executable and job. Full request at 20 m/s with μ=tan(15°) and one brake activation. Distance integrates speed from t=2 to 0.5 m/s. RMS uses the first 10 s. Rotation integrates body yaw to run end.

| Experiment | Plane distance m / rotation ° | Bank distance m / RMS m / rotation ° |
|---|---|---|
| G 58% | 87.22 / 177.25 | 108.47 / 7.515 / 256.96 |
| G 65% | 84.33 / −0.013 | 106.41 / 5.547 / 196.36 |
| B6 fixed 65%, I=1.6 | 83.77 / −0.012 | 108.12 / 5.856 / 235.18 |
| B7 block | 83.77 / −0.00025 | 96.35 / 8.087 / 19.45 |

B7's shorter distance accompanies lane departure. B6 reverse and both full bank stops fail. Reserve dedicated work for transfer-sensitive proportioning, locked lateral response and then independent slip control. Proving 15 m, constant 30 m and variable 30 m recorded continuous entries at 95.886, 136.044 and 129.204 km/h with B6 at 60 Hz. Retain coarse overlap as a failure. See Review CaseResults.csv, AdditionalCases.csv, ThresholdCheck.csv, LoopComparison.csv and EnergyAccounting.md.
