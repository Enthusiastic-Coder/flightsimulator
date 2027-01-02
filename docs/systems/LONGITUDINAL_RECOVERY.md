# Airbus longitudinal recovery • 4G-B

Experimental assessment for this desktop simulator. Production remains K2/M2 with simulator inversion, R0, T0, F0 and existing physical safeguards. Direct Law, manual throttle and disengaged guidance remain the startup baseline. No new gains or settings persist. Preserve historical 4B, 4C and 4D comparisons.

## Control order and conventions

TrackerAirbusRigidBody samples the preceding completed force interval. F4 averages per-leaf body specific force in g. It retains the [existing validity and gravity conventions](../physics/FORCE_MEASUREMENT.md). Positive body X moment pitches up, positive native elevator unloads. The pilot and AP supply demand, the independent A/THR uses the preceding energy eligibility and unload, then the flight computer limits demand and updates the elevator before automatic trim. The engine response and aerodynamic moments feed the next physical solve. Flight director shadow calculations do not command the aircraft. See [flight controls](FLIGHT_CONTROLS.md).

AirbusFlightControl.h uses filtered load (0.15 s), protected reference (0.20 s and ceiling), error e = reference − filtered load and scale S scheduled with pressure, mass, inertia and configuration. Native elevator in degrees before limits is −Kp S e + Kd sqrt(S) q + I + recovery. Pitch rate q is in degrees/s. The respective A320/A380 values are Kp 5.5/6.5 deg/g, Kd 0.85/1.05 s, Ki 2.2/2.0 deg/(g s). Proposed I = clamp(I − dt Ki S e, ±8°). Existing blocking covers invalid loads, blend below 0.85, lag above 2° in the driving direction and travel saturation, with 0.35 s stop back-out and flare gating. There was no hard integral or elevator stop on the principal G1 failure. A smaller load reference while climbing can charge positive I even without a stop.

Automatic trim senses actual elevator, filtered over 1.5/1.8 s with equal persistence, 0.25/0.30° deadband, 0.080/0.065 per second transfer and 0.30/0.25°/s maximum. Trim travel remains ±10°. Manual override, ground, flare, invalid air data, protection and manoeuvre inhibits retain priority. Measured positive stabiliser motion also unloads. On A320 G1, trim moved during 8.8 seconds of unloading and continued after the transient. A correct transfer sign alone cannot establish correct timing.

## Experimental selection

In F11 select Normal, F4 leaf mean and 4D handover, then select a study. Return to Original and F0 and disable experimental handover for historical comparison. Select Direct and disconnect AP and A/THR for manual operation. The revised loop requires manual Normal Law energy eligibility, measured airborne data and the existing clearance and contact gates. Outside F4 the study is inactive. No automatic AP re-engagement or path target. The A/THR floor is a separate previous-sample decision, valid only in eligible CAS operation. Its change can persist via the normal controller state. Start fresh for comparisons.

| Study | FS_4GB_MODE | Change from 4D |
|---|---:|---|
| G0/G1 | 0 | F0 or F4, unchanged |
| G2 | 1 | During unload above 0.001 g, prevent positive I growth beyond max(0, prior) |
| G3 | 2 | Pause trim when unloading above 0.001 g or absolute q exceeds 0.5°/s |
| G4 | 3 | G2 and G3 |
| G5 | 4 | G4 and reserve |
| G6 | 5 | Reserve only |
| Diagnostic | 6–9 | Freeze I, suppress I contribution by zeroing the diagnostic state, halve Ki or inhibit trim only while eligible |
| G7 | 10 | Transfer like-signed I into measured automatic stabiliser motion |
| G8 | 11 | G7 and reserve |

G7 subtracts clamp(3 Δstabiliser, min(0,I), max(0,I)) from proposed I over consecutive eligible automatic trim samples. No command is applied directly to the stabiliser. The factor is a local moment sensitivity estimate. The fixed-state scans at 20 checkpoints found ratios 3.06–3.18 and 2.79–2.84. It is not an aircraft specification. Reserve adds up to 6 kt above VLS where the bounded target lacks that buffer, limited by Vmax and the prior 0.6 kt/s build and 0.15 kt/s decay rates. The selected value stays separate. This replaces the temporary 4D wide-body margin during eligibility. It is a sensitivity test and can sustain a climb, so it is rejected for deployment.

## Reproduction and limits

From the build directory use FlightSimulator.exe --measure-leaf --autothrust-withdrawal OUTPUT with FS_4GB_MODE set for calibration only. Use --measure-legacy for F0. The deterministic replay runs from the original solved launch. FS_4GB_AT selects the branch in simulation seconds, default 12 before the scripted disconnect. FS_4GB_SWAP changes only F0/F4 selection while retaining filter histories. FS_4GB_SECONDS, FS_4GB_HZ (30, 60, 120), FS_4GB_REVERSE and FS_4GB_RECORD select duration, controller rate, reversed aircraft order and native capture. Leave optional switches unset for ordinary comparison. Use --autothrust-handover for the historical matrix with branch at zero. No serialized whole-simulator snapshot is claimed.

A320 G1 accelerated through the 30 m guard at 102.667 s and 162.44 kt after climbing to 336.79 m. G8 reached it at 150.167 s and 124.47 kt. A380 G6 met the original band at 300 s and climbed at 11.48 m/s by 600 s. Neither result permits production use. The 60 Hz standalone runner ignored T1 rate changes in the leaf history. Keep 150/180/240 Hz coupled rate comparisons distinct from true fixed-rate convergence. No natural long-period damping estimate is established. See [4G-C](../next-stage/STAGE_4G_C_BRIEF.md) before reconsidering aerodynamic equilibrium.

## Verification

The 163 matched case names produced 13 guards in F0, 17 in F4, 16 in G6 and 15 in G8. G8 introduced an A320 TailAlone clearance failure and G6 introduced a TailDropStickForward failure relative to F4. The final executable matched 286 selected regression CSVs. G8 repeats in both orders and reversed G6 matched all six full trajectory CSVs. Analytical force and schedule tests passed 5,469 rows. Scripted Windows checks passed 153 rows. Median post-withdrawal step times in three instrumented 70 s runs were 57.1/53.0 microseconds for F4 and 54.4/54.9 for G8 on A320/A380. See the managed job for limitations and rejected ablations.
