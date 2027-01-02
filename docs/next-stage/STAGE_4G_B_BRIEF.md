# 4G-B • Sustained recovery

## Stage 4G-B • 2027-01-02

See [results and unresolved gates](../systems/LONGITUDINAL_RECOVERY.md). Keep the original brief as history.


## Stage 4G experimental review

Freeze F4 and the F0 comparator. Replay TailDrop300 from the same solved state, including AP disconnect at 12 s. Inspect the A320 102.67 s guard and A380 −0.645 kt terminal VLS margin. Separate integral and actuator limits from engine pitching moment and trim bias. Keep F5 as sensitivity only. Defer contact tuning to [K3B](STAGE_4F_K3B_BRIEF.md).

After [feedback migration](STAGE_4G_BRIEF.md), freeze sensor filtering and delays. Reproduce sustained withdrawal and recovery at both load extremes. Log commanded and measured g, angle of attack, authority, trim, actuator saturation, energy and mode transitions. Separate a physically unavailable response from windup, controller handoff and protection limits. Include manual and automated holdouts, flare, bounce and go-around. Reject gains that depend on a particular leaf schedule, hide guards or erode calibrated protections.
