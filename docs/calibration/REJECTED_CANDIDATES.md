# REJECTED CANDIDATES

## Stage 4G-C2 • 2027-01-02

Combined −2° and projected flap gives 15 terminations versus 13 over 163 cases. Four new failures and two newly completed. Through-CG and disabled propeller effects are diagnostic only. Preserve the failed 18-pass governor solve and stale framebuffer capture. See [equilibrium and laboratory guide](../physics/GEOMETRY_C2.md).

## Stage 4G-C • 2027-01-02

Both signs of 2° wing or tail change shortened the A320 F4 withdrawal. Preserve failures and decline promotion. See [study](../physics/GEOMETRY_STUDY.md).


## Stage 4G-B • 2027-01-02

[4G-B](../systems/LONGITUDINAL_RECOVERY.md) rejects positive integral blocking during energy unloading, trim gating alone, a permanent eligible CAS reserve and 3:1 transfer for general adoption. Prolonged A380 climb invalidates a favourable 300 s endpoint.


## Stage 4G experimental review

Reject treating aerodynamic gear drag as wheel contact. F4 and F5 fail the A320 sustained clearance screen at 102.67 s and 102.97 s. F3 fails at 102.67 s. Reject promoting these signals with present control calibration.

## 4F-K3A experimental review

Reject unrestricted B3/B4 recovery and isolated removal of clipping. Do not promote the combined revision. Unverified material travel, discontinuous support work and incomplete coupled convergence gate impact calibration.

## SDK-M1 review

Absolute float epsilon rejects valid scaled matrices even in double. Historical adjugate retained only in the engineering comparator.

## Stage 4F-K3 review

Withhold B3/B4, unrestricted operation and combined timing/rotation changes. Lower leaf peaks coexist with large post-travel demand, incomplete convergence, changed bounce histories and residual energy losses.

## 4F-K2 withheld changes

Do not infer a resolved impact from higher Hz, a solved constraint from low drift or universal controller equivalence from an identical mechanical state hash. Reject uncapped work per presentation frame and silent time loss. Defer T1, T2, fitted spawn and revised contact adoption to independent review.

## 4F-K1 • integration withheld

Historical H2 GLM frame arithmetic changed the clipped peak. Do not substitute --math=M2 for the new default. K3–K5 improve smooth cases but substantially change Sequence38. K0 preserves the small determinant pathology. No independent case for M1 over K2 on smooth accuracy.

[4F-J2](../physics/MECHANICAL_TRAVEL.md) rejects L3 unrestricted storage and sequential B1 as production solutions. B1 missed the A320 bounce/recontact criterion. B2 is unresolved.

Engineering evidence from VehicleWheelPhysicsStage4FC_20261231_151009_094. Historical file names in these notes are relative to that evidence set. See the [archive inventory](../calibration/ARCHIVE_INDEX.csv).

## CandidateComparison

### Audi-only controlled comparisons

Commands and initial states match apart from the named treatment. Brake cases 0 to 5 repeat the historical switch reset for ten seconds. Cases 6 to 11 apply the same switch once and extend observation to sixteen seconds. Subtract six for the solver ID. Aircraft have no alternative tyre solver selected.

| ID | Change | 60 Hz ring coast change J/kg | 240 Hz single-switch RMS m | Decision |
|---|---|---:|---:|---|
|0|Legacy square grip and spin update|-1.018|0.050|Retain for compatibility, fails grip and local energy|
|1|Projected frame, common spin axis, independent limits|+4.915|0.221|Reject|
|2|Legacy with radial cap|-7.932|0.054|Reject as a stand-alone passivity correction|
|3|Frame and radial cap|+7.254|0.246|Reject|
|4|3 with an 8 ms minimum velocity-relaxation horizon|-2.406|0.284|Reject, residual positive ticks|
|5|Common free axle impulse and ideal brake lock|-0.509|0.285|Retain for controlled experiments only|

The 8 ms horizon is a numerical sensitivity test. It has no independent tyre relaxation calibration. Model 5 retains this lateral horizon, uses the actual step for the free longitudinal reduced mass, and uses a bounded locked longitudinal demand under full braking. All projected modes use load divided by 9.80665 for a local proxy mass. They do not include simultaneous coupled contact effective mass. No friction coefficient was raised to preserve stopping distance. Reducing the simultaneous grip capacity increases the measured stop by about 26.3 m. That change alone is not proof of an incorrect stop. The unvalidated axle constraint, drift criterion failure and lack of full suspension closure prevent acceptance.

When studying the new modes run the explicitly labelled tyre study. The historical Stage 4F-B lapTangent and lapDisk flags remain separate comparators. Nothing selects a new model in normal driving.

## Other comparisons to preserve

- [Structural A/C/H](../physics/STRUCTURAL_CONTACT.md). C assumes full angular impulse. H increases depression and recurrence. Retain the analytical control without adopting either law.
- [4E](../physics/FORCE_MEASUREMENT.md). Corrected reporting is accepted. Immediate feedback replacement is rejected because it changes closed-loop behaviour, including severe bounce and loss of clearance.
- [4B–D](../systems/AUTOPILOT_AND_AUTOTHRUST.md). Guarded unloading, sustained bias and phase handover remain experimental. Short windows and CAS minima alone cannot qualify them.
- Keep attempted bank compensation, guidance, turbulence and thrust refinements tied to their individual Stage 3B/3C dispositions. Avoid enabling rejected feedforward by inference from a chart. Preserve the 8B Harrier reference release without representing timed launches as equilibrium.
- Avoid clearing shared scenery from isolated trim work or reinstating unused Qt GPU timer wrappers. See [ownership](../ARCHITECTURE.md).

## Stage 4F-A • 2026-12-31

Exclude RejectedTrial (2c662143758f8d9f795c68852f0e35d7aa31f4146c67762ab7a9d92568439dac). Internal separator stops were incorrectly admitted, and 400 t used 155 instead of 177 kt. Corrected K still delivered up to 3.901 m/s inward after predicting closure. D showed 29.87% impulse spread at 350 t and 110.47 g at 300 t / 120 Hz. P reached 120.40 g at 300 t / 240 Hz. No promotion. Historical isolated effective mass C and relaxation H remain rejected. See CandidateComparison.md and CandidateScreens.csv in the [handover evidence](../SESSION_HANDOVER.md).

## Stage 4F-D wheel results

Audi C/D reached √2 utilisation, E produced positive work in the independent solve, and F/G reached 4.448/7.515 m RMS at 60 Hz against 0.20 m. G stopped in 110.68 to 105.53 m across four frequencies, outside 2%. The first build used an invalid symmetry expectation with a non-diagonal tensor and ordered updates. Its failed output is preserved. The corrected test reflects the tensor and reverses the sweep. No numerical acceptance tolerance was relaxed. The supplementary Split65 research image 7fa39494a32d5d8f34be408d01122d9f2d6e255abbc1bb0c1bbc3304ff8a277a improved the flat response but left 5.55 m first-ten-second ring RMS and approximately 196° integrated body yaw rate at 60 Hz.

## 4F-E dispositions

Reject one sequential sweep as a general static equilibrium method. The accumulated solver remains diagnostic despite passing isolated reference checks. Reject treating all unbraked wheels as anchors, adopting a higher friction coefficient to force a hold, or classifying the 14° Audi and SR22 pitch failures from μ alone. Do not infer an acceptable carrier model from prescribed platform tests.

## 4F-L • invalid loop controls

Reject scalar height selection for the inverted road. Reject the 10 m overlap and nominal 50 m edge departures as validation references. Reject an inversion followed by a fall and recontact as a continuous loop. Preserve impact failures and avoid absolute speed claims from the diagnostic spin approximation.

## 4F-D2 rejected for adoption

G 58% rear lock, excessive front bias front lock, B4/B5 bank departure, B6 reverse spin and timestep sensitivity, B7 radial failure and CPU overhead. Do not infer a successful integrated landing from first touchdown. Do not use spring mass to tune the inverted loop.

## 4F-F • No contact promotion

J fails repeatability across leaf rates. S exchanges 36.16 for 18.53 g at 350 t 60 Hz with biased overlap growing from 209 to 250 mm and 9 to 14 strike windows. Reject face filtering alone, the unresolved coarse-road loss and the high-speed post-landing guard as production solutions.

## 4F-G • no universal controller

Reject full-demand lane tracking with E2, universal 65/35 reverse bias, axle pairing as a universal split-grip fix, fastest-wheel truth and a presumed 10–20% optimum. At split .10/.20 B7 C2 needed 267.52 m versus C1 171.93 m. E5 improves banking by reducing delivered effort and fails at high speed. Preserve all as experiments. No ABS controller is approved for aircraft.

## 4F-H negative results

R1 and R7 inherit explicit-rate energy growth. R4 retains high-rate phase error. R5 free energy is not exact. No method repairs discarded impact torque. Reject a wholesale maths swap as a drift remedy.

## H2 promotion gates

The small determinant fallback is unsuitable for scaled systems. Do not promote M2 on ordinary smooth agreement alone. Do not remove safeguards or use L1 as a production model. The L2 norm threshold changes the envelope and L3 requires an independently justified impulse source.


## Stage 4F-I update

Reject interpreting low visible displacement as convergence, increasing the pass cap as a fix, and labelling a terrain teleport as support work. Do not promote the paired solver for impacts or 960 Hz solely on drop refinement.

## Stage 4F-J review

L1 unrestricted replay over-rebounds. L2 still clips continuous loads. L3 improves the A380 pod but fails physical wheel travel, order and convergence screens. S lowers peak g while reaching 152 mm pod excess. Audi 12 still fails the severe landing and increases unexplained loss. No production replacement.
