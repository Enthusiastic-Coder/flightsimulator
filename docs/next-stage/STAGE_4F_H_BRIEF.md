# 4F-H • Rotational integration

Measure the actual C++ RigidBody before changing integration. The 4F-F Python reproduction of asymmetric torque-free rotation at 150 Hz showed about 0.556% inertial angular momentum drift and 1.206% rotational energy increase in ten seconds. It did not execute production C++. Retain that distinction in regression tables.

Capture per-leaf body rates, tensor, orientation, applied torque, world H = R I omega and K = omega dot I omega / 2. Verify signs, principal-axis, asymmetric, high-rate and mirrored fixtures with step refinement and inertial torque impulses. Compare explicit Euler, midpoint, implicit midpoint, quaternion updates and world angular momentum formulations independently. Track norm, phase and energy separately. Compare production aircraft and car histories before any promotion. Preserve all 4F-G controls as opt-in.

## Completed investigation • 4F-H

See [handover](../SESSION_HANDOVER.md) for the measured results. Revised integrators remain experimental. The GLM comparison detected scale-dependent inverse failure and confirmed algorithmic drift on ordinary tensors.
