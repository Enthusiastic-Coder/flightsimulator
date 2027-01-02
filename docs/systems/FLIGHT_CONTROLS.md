# Shared Airbus controls

## Stage 4G-B • 2027-01-02

See [longitudinal control, trim and recovery candidates](LONGITUDINAL_RECOVERY.md). F0 remains the production feedback path.


Use AirbusFlightControl.h in namespace AirbusFBW as the canonical executable specification. Settings defaults are **Direct**, alpha/load/pitch/bank/yaw/coordination options true, automaticTrim, flare, independentAilerons, recovery, sustained and handover false. Saved preferences can differ. Inspect actual loaded settings and diagnostic phase. A true protection setting alone does not establish control authority in Direct.

Processed stick and pedals enter aircraft input handling. In Direct inspect the requested deflection and hydraulic response. In Normal the stick requests load and roll response. AP supplies deltaNz and bankTarget through arbitration. The law filters measured load, applies protected reference and bounded pitch P/I with rate damping, limits control authority and avoids integrating further into saturation. Roll-rate feedback and bank hold operate with bank limits. Yaw damping and turn coordination retain rudder allocation. Check activation blend, required sensors, ground contact, flare, trim eligibility, pressure and replay before interpreting a demand. Overspeed is advisory.

|Parameters in source order|A320|A380|
|---|---|---|
|Reference kg|62500|400000|
|Roll °/s, hold/limit °, pitch up/down magnitudes °|15,33,67,30,15|15,33,67,30,15|
|Pitch P,I,D|5.5,2.2,.85|6.5,2,1.05|
|Roll P,I,damping clean/flap|.62,.30,.59,.86|.47,.24,.33,.82|
|Yaw D, approach yaw/beta/coordination|.75,1,1,1|.47,1.25,.52,.55|
|Trim gain, °/s, filter s, persistence s, deadband °|.080,.30,1.5,1.5,.25|.065,.25,1.8,1.8,.30|
|Flare entry/cue m, stick, damping, stability, pitch washout|15.24,9.144,25,1.05,.85,true|30.48,15.24,25,1.20,.28,false|

Use the following sources for exact branch-specific thresholds, units and transitions. Do not apply a tabulated gain independently of its scaling, phase, sign and actuator.

- AirbusFlightControl.h Parameters and the update logic around nzFiltered, antiWindup, unload and recovery. Follow load availability, phase debounce, blend, integral tracking and the ±8° pitch integral bound. Compare actual elevator with demanded elevator. The common travel limits are 35/25/25° elevator/aileron/rudder and 80°/s. Aircraft-specific geometry remains authoritative.
- AirbusAlphaCalibrationData.h and A320FlightEnvelope.cpp / A380FlightEnvelope.cpp for configuration and Mach schedules. Check measured alpha against current Alpha Prot and Max. Never relax thresholds to mask withdrawal.
- AirbusAutomaticPitchTrim.h Computer owns sustained elevator transfer. Both have 10° travel, noseUpSign −1 and transferSign +1. Preserve clearance hysteresis, ground and asymmetric inhibits, nose-up inhibition in recovery, flare hold, manual priority, latch and explicit rearm. The pitch trim controller rate and physical hydraulic rate differ.
- AirbusFlare.h Computer transitions Off, Standby, Armed, Flare, Touchdown, GoAround with common speedCueGain .10. It shapes manual response. No automatic landing.
- AirbusSpoilerController.h schedules differential roll, speedbrake and ground dump under interlocks. AirbusSpoilerAerodynamics.h owns aerodynamic increments. A380AileronSchedule.h allocates linked or independent targets. Compare each physical channel, rate, hinge and animation.
- AirbusAutopilot.h, AirbusGuidance.h and AirbusAutothrust.h hold arbitration, eligibility, slew, gains, saturation timers and protection withdrawal. TrackerAirbusRigidBody.cpp feeds sampled data into those paths. [Force feedback](../physics/FORCE_MEASUREMENT.md) remains legacy. Direct selection or loss of valid flight conditions withdraws AP. Treat A/THR independently.

The trim-phase audit found a stale 10 Hz clearance reading at 14.53 m actual versus 15.03 m cached. Intermediate clearance now uses current elevation and sampled terrain, with fresh queries near the boundary. Preserve 25 m engagement and 15 m inhibition and immediate loaded-wheel checks.
