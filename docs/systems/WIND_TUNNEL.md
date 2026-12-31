# Virtual tunnel and live flow

F11 Wind Tunnel and Ctrl+Shift+W expose a fixed-state isolated evaluator and a live read-only aircraft overlay. Copy pose and controls into a separate test state. Change speed, incidence, sideslip and available configuration there. Live sampling observes actual generator output. Do not run a second live aircraft or drive actuators from a diagnostic. Inspect panel IDs, relative velocity, q, section loads and moments separately from global totals. Restore camera and focus on exit.

AeroFlow, AeroFlowDisplay, AeroFlowPanel and AerodynamicDiagnostics distinguish ambient, measured model-local and estimated induced flow. Frozen field streamlines and time-advanced particles have different semantics. Use simulation time, freeze on pause, avoid duplicate wind, wake or propeller correction. Colour vectors are diagnostic approximations away from sampled locations. No CFD or reconstructed historical wake. v8 records CG wind only.

The shared tunnel study covered 18 fixed cases, 16 identical trajectory pairs, six exact repeats and 175 unchanged reference files. The 76 scripted runtime checks and 56 short profiler captures did not complete the full benchmark matrix. See the local SharedVirtualWindTunnel EngineeringReport and FieldApproximationLimitations.
