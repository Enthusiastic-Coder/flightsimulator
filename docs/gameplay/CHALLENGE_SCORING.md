# Landing scoring and debrief

Configurable proposal for [GC2](FLIGHT_CHALLENGES.md). Version thresholds by aircraft, approach and runway. Normalise each measurement to its awarded range. Score first contact, subsequent bounces and final rollout as separate events within the same budget.

| Measurement | Proposed points |
|---|---:|
| Touchdown position | 200 |
| Centreline accuracy | 150 |
| Vertical touchdown velocity | 150 |
| Approach speed accuracy | 100 |
| Heading alignment | 100 |
| Approach stability | 100 |
| Wheel and structural loads | 100 |
| Braking and rollout | 100 |
| **Total** | **1,000** |

Measure touchdown along the runway and signed lateral displacement from centreline. Use approach windows in seconds for speed, alignment and stability. Interpolate contact times and integrate actual leaf impulses. Use normal impact speed relative to support, suspension travel, duration, structural site and validated loads. A single force spike cannot determine a structural penalty. Test the score over several integration schedules before competitive use.

Apply configurable penalties for tail, engine-pod and wingtip strikes, excessive bouncing, excursions, overload, overspeed, stall, missed checkpoints and unstable continuation. Avoid penalising the same event twice. Award appropriate go-arounds where the scenario permits and record the reason. Separate assisted and unassisted records.

The post-flight debrief should show touchdown measurements, flight-path graphs, individual wheel loads, braking distance, airspeed history, wind conditions and personal best comparisons. Support cinematic replay and MP4 export. Identify missing legacy channels explicitly. See also [carrier scoring](CARRIER_OPERATIONS.md).
