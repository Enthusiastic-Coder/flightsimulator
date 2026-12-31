# Stage 4F-A • Coupled structural-contact investigation

**Historical brief.** The 2026-12-31 investigation retained production behaviour. See the [handover](../SESSION_HANDOVER.md) for outcomes, new selectors and outstanding failures. The original objectives follow. Investigate the mismatch between linear and angular response in the presence of structural stops, separator dynamics and simultaneous wheel support. A low peak load alone is an unsafe selection metric. Treat this as an investigation with the option to retain existing production behaviour.

## Reconstruct before changing code

Use the [build shell](../BUILD_AND_TEST.md) and preserve the executable, working tree and SDK identity. Read [structural evidence](../physics/STRUCTURAL_CONTACT.md), [force measurement](../physics/FORCE_MEASUREMENT.md), [energy ledger](../physics/ENERGY_AND_MOMENTUM.md) and [wheel audit](../physics/WHEEL_AND_SUSPENSION.md). Under `build\calibration-results` inspect these local sets or their verified ZIP members.

- `AirbusStage4EForceCacheMeasurement_20261231_120540_888` compares feedback definitions. Keep production legacy feedback throughout contact comparisons.
- `AirbusStage4FStructuralContact_20261231_130331_050` contains EngineeringReport.md, Impact.json, ContactGeometryAudit.md, EffectiveMassDerivation.md, AngularResponseAnalysis.md, CandidateComparison.md, ImpactTimeline.html, Final and SupplementA/C/H. Compare raw branch records, not just the last UI sample. Study the offline four-contact sweeps before duplicating them.
- `CircularRunwayStage4FB_20261231_135547_432` defines the corrected geometry control. `VehicleWheelPhysicsStage4FC_20261231_151009_094` distinguishes slip creep, driver resets and wheel energy. Keep reference tyres. Isolate existing wheel defects as confounders.

In the configured PowerShell session run one fresh controlled reproduction per policy. Check available space first.

```powershell
ctest --test-dir $build -R 'Structural|Wheel|Tyre|Force' --output-on-failure
foreach ($policy in 'A','C','H') {
    $dest = Join-Path $fresh "stop-$policy"
    if (Test-Path $dest) { throw 'Choose a new destination' }
    & $exe "--stop-$policy" --autothrust-contact $dest
    if ($LASTEXITCODE) { throw "Inspect $dest" }
}
```

QtMain.cpp consumes the first option before the calibration command. A reproduces assigned mass, C the isolated mass and H the relaxed comparator. These are lab selectors. Normal runtime keeps the study off. Inspect tests/StructuralContactTest.inl (`testStructuralContact`), StructuralContact.h (`evaluate`), tests/report_structural_contact.py and archived Methods. Verify current script paths before generating reports. Restore only needed members to scratch. Keep the A380 geometry and speed history, control schedule, weight, terrain, wind and event timing identical.

## Follow the impulse

1. Audit TrackerAirbusRigidBody.cpp and BA380RigidBody.cpp geometry and mass against Impact.json. At 350,000 kg, outer anchor (-26.4, 2.33, -1.83) m gives body arm (-26.393423, -4.049847, 1.138354) m. Use full inertia including off-diagonals. Check the separator and reference length offsets before comparing mesh clearance.
2. Trace SpringForceGenerator.cpp support query and relative velocity, SpringModel.cpp spring, damper, separator collision and body stop, AircraftWheelContact.h wheel reactions and tangents. Record all constraints sharing the leaf. Verify moving support velocity sign with co-moving tests. A static runway cannot expose that bug.
3. Follow JSONRigidBody::onUpdateHelper and onUpdateFinal into RigidBody::update. The stop contributes J/dt through the accumulated wrench. Count it once. Use StepImpulseAudit.h for per-leaf raw and limited torque, gyroscopic term and measured angular response. Identify lever arms and unresolved support reactions before coalescing by parent step.
4. At 46.15 s expect outer closure about −5.27536 m/s. Assigned 138,400 kg gives about 730,110 N s. Isolated 105,092.69 kg gives about 554,402 N s. These are individual estimates. The entire interval gave 891,579 N s net and 19.44841 MN m s raw angular impulse versus 1.20730 MN m s measured angular momentum change. A limiter on summed torque can remove most angular response while leaving translation intact. Account separately for rotating axes and gyro. Do not assign the entire discrepancy to one pod.

## Analytical controls

For one instantaneous frictionless contact, fixed configuration, stationary rigid infinite support, no simultaneous constraints, no clipping or other impulses, take an outward unit normal n, contact arm r from CG and all vectors and inertia in one orthonormal frame. In world axes use `I = R Ibody Rᵀ`. Relative normal speed is `vn = n·(v + ω×r − vsurface)`. For vn < 0 and restitution 0 ≤ e ≤ 1,

```text
meff = [1/m + n·((I⁻¹(r×n))×r)]⁻¹
J = −(1+e) meff vn
Δv = J n/m
Δω = I⁻¹(r×(J n))
vn' = −e vn
ΔK = J vn + J²/(2 meff) = −(1−e²) meff vn²/2
```

Use zero impact impulse when separating. Test centre, mirrored arms, rotated anisotropic tensor, off-axis normal, tangential motion, near-zero closure and e=0/1. Check positive finite denominator and impulse units. A mobile second body adds inverse response and receives opposite impulse. A moving prescribed surface can perform work. Subtract that work before testing dissipation.

For simultaneous points the cross-response `Kij = ni·nj/m + (ri×ni)ᵀ I⁻¹(rj×nj)` is generally nonzero. Independent diagonal estimates can unload or overdrive neighbours. A previously computed spring or wheel impulse can already be resolving the same closure. A clipped angular update changes K itself. Consider explicit reference solutions for small systems and compare ordering, convergence, residual normal speeds, nonnegative impulses and unloading. Redundant constraints may have different allocations despite similar net sums. Separate external force integration from constraint impulses. Do not remove safety guards or bypass the torque limiter to manufacture agreement.

## Proposed experiments and decision gates

- Replay A/C/H first. A, C and H produced roughly 36.16, 26.9 and 7 g historical peaks with depressions 0.209, 0.239 and 0.308 m and 9, 9 and 20 episodes. **Do not repeat effective mass alone or dt/(dt+0.05) softening as fixes.** Neither resolves the coupled response.
- Progress through free body, single pod, paired symmetrical and asymmetric contacts, multiple simultaneous pods, loaded gear plus pod, separator bottoming, unloading and repeated bounce. Include normal and oblique, stationary, translating and rotating support, slopes, ring seams and flat controls. Test order reversal and permutations, grazing and high closure, initial overlap and resting support. Distinguish impact restitution from bounded penetration recovery. Log correction work explicitly.
- Keep the 350 t A380 bounce, light and heavy variants including 500 t, normal landings, Harrier underside contacts and SR22 +15° and +20° gradient events. Include negative gradients, A320, Audi and no-contact references. Use identical initial states, controls and atmosphere at 30/60/120/240 Hz and isolated 480 Hz where useful. Compare actual leaf durations. Preserve failed guards and invalid fixtures.
- Per leaf record time, contact IDs, gaps, separator state, support velocity, pre/post point velocity, all impulse components, reaction arms, normal/tangential work, clamp state, external impulses and energy. Reconcile mΔv and world ΔL about CG against applied impulses including gravity and aero, then reconstruct the discrete integrator residual. Track translational, rotational, spring, separator and wheel energy plus friction, damping, actuator and support work. A force times pre-step speed alone omits the quadratic impulse term.
- Declare tolerances from analytic precision and baseline convergence before ranking candidates. Require passive isolated impacts, bounded correction and friction, no attractive stops, accounted momentum, stable order/timestep behaviour, controlled penetration and rebound and no unexplained regressions. Report peak, impulse, duration, recurrence, residual and full trajectory. A guard termination is not proof of impossibility.
- Keep alternatives isolated until evidence warrants adoption. Repeat deterministic outputs and historical suites with the **final executable**. Verify F11, live contact, recording, replay, exports and matched cost. See [validation](../calibration/REGRESSION_PROCEDURES.md). Preserve defaults and all failed evidence. Defer tyre, static support, feedback and recovery changes to their own stages.

## Exact historical controls

Use the Stage 4C P0 350,000 kg 60 Hz launch within the contact suite. Inspect FlightCalibration.cpp, AirbusTrimPhaseCalibration.inl and tests/RuntimeForceMeasurement.inl alongside archived Final output. The engine_under_pod_1 primary leaf lasted 1/180 s. Its 131.42 MN normal term gives the 730,110 N s stop. All springs over the complete interval gave 914,063 N s aggregate. BA380RigidBody.cpp sets the pod channel to half the construction mass (276,800 kg), not half the later test mass. Do not recompute that legacy control with 175,000 kg. The limited integral was 1,207,165 N m s and the measured change 1,207,300 N m s. Preserve their vector distinction.
