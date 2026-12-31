# REJECTED CANDIDATES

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
