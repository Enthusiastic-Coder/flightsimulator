# 4G • Feedback migration

## Stage 4G experimental review

Experimental results are in [Force measurement](../physics/FORCE_MEASUREMENT.md). Retain F0. Continue with [4G-B](STAGE_4G_B_BRIEF.md) before any production migration.

## 4F-K3A experimental review

Use the unchanged K2 M2/R0/T0 baseline for airborne feedback. Separate gear contact, touchdown and landing-dependent calibration until mechanical gates pass.

Wait for validated contact impulses and static support. Reproduce [4E measurement](../physics/FORCE_MEASUREMENT.md) with legacy, last branch and both interval rotations before selecting sensor time and bandwidth. Verify delayed samples, gravity removal, invalidation on resets, protection eligibility and aliasing at touchdown. Compare identical captured wrenches first, then closed-loop manual, AP, A/THR, trim, flare, bounce, gust, alpha and load disturbances on both Airbus types. Keep a legacy comparator. Require documented intentional differences, timestep robustness and final executable nominal and cross-vehicle regressions. Avoid simultaneous gain or recovery tuning. Sustained withdrawal recovery follows in 4G-B.

Test first valid sample acquisition, filter state, integral response and reversion with deliberate loss of load data. Reproduce the A320 withdrawal and A380 350 t and 500 t bounce. Establish any required protection recalibration from measured authority in a separate controlled change.

## 4F-F gate

Do not feed the lower compliant strike peak into Normal Law. Contact timing, clipping and aliasing remain unresolved. Validate the open-loop interval rotation against historical and joint impulse ledgers before any closed-loop migration. Follow with [4G-B](STAGE_4G_B_BRIEF.md).
