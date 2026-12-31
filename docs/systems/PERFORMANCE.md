# Measuring performance

Historical redraw near 40 FPS, cockpit observations around 15–20 FPS and later near-60 FPS captures describe different workloads and pacing. At 60 FPS the frame budget is 16.67 ms. A capped replay may hide added CPU work. Occasional long presentation stalls remain open for 4H.

Use F11 Performance and the [scripted benchmark](../BUILD_AND_TEST.md). Pin executable, airport, pose or replay time, pause, view, viewport and framebuffer, DPI, LOD, effects, shadows, weather, swap interval, cap, instrument rates and power state. Warm caches. Repeat three times without competing calibration, then swap order. Report average FPS, median, p95/p99 frame time and worst stalls. Separate physics, paint, scene submission, uploads, allocations, GPU work, swap and scheduler delay. Keep query availability explicit. Avoid blocking readback. FramePerformance owns optional GL timing resources. See [lifetime faults](../ARCHITECTURE.md).

4F-C paired paused chase checks measured 60.026 / 60.010 FPS without plot and 60.026 / 60.035 with plot. This narrow test cannot resolve live cockpit cost or attribute GPU stalls. Record cache hit rates and PFD, ND and ENG paint intervals before blaming wheel or FCU code. Preserve cached textures and configurable refresh.
