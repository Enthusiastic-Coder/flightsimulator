# 4F-G • Dedicated braking, ABS and directional stability

Research gate only. Start from [4F-D2](STAGE_4F_D2_BRIEF.md) and [integrated contact](STAGE_4F_F_BRIEF.md). Reproduce the pinned BrakeAudit and RigSummary before changing code. Freeze production, Candidate G, B6 and B7. Use calibrated 1.6 kg m² only as a sensitivity centre. No verified production inertia is available.

1. Measure signed contact speed, lock order, brake heat and spin momentum. Resolve free, spinning, locked and static wheel states with finite torque and independent analytical checks in both directions.
2. Compare equal total demands at fixed bias, axle and per-wheel load proportioning. Use matched steering, delay, actuator limits, split friction, unloaded contacts, release and repeated stops. Evaluate open loop before driver feedback.
3. Only then study an opt-in wheel-slip controller with rate-limited pressure, sensor latency, hysteresis and low-speed handoff. Preserve pedal demand. Keep ABS, anti-skid and stability control separate. No artificial yaw torque.
4. Run flat, bank, grade, reverse, crosswind and touchdown holdouts with distinct leaf schedules. Compare integrated body yaw, inertial heading, lateral departure, radial RMS to stop and at ten seconds, stopping path, steer response and energy. The banked B7 reference at 60 Hz departs by 23.88 m despite limited rotation. Preserve the historical 0.20 m objective, grip ≤1.001 and distance spread below 2%. Independently integrate the remaining friction after lateral support.

Keep contact failures visible and separate from control limitations. Require disabled-path regression, two deterministic sweeps, visual checks and verified archives. No promotion or Airbus feedback change without separate review.

## Result • 2027-01-01

The [current handover](../SESSION_HANDOVER.md) identifies the completed study. No production approval. Fixed 65/35 is a useful flat comparator, E4 helps reverse, E5 improves central banking, C1 reduces lock but misses several directional and sampling targets. Require measured tyre data, validated reference speed, a properly closed energy balance and independent yaw stability research before generalisation. Proceed separately to [4F-H](STAGE_4F_H_BRIEF.md).
