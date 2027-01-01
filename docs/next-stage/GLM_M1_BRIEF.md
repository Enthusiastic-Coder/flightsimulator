# GLM-M1 remaining simulator mathematics

Future work independent of [SDK-M1](SDK_M1_BRIEF.md). Begin with the [K1 conventions and ownership boundaries](../physics/PHYSICS_MATHEMATICS.md). Map the remaining custom types, units and operation order before selecting individual migration candidates. Retain documented adapters where conversion would add risk without benefit.

1. Inventory wing and aerodynamic panels, controls, propeller and engine calculations, gyroscopic terms and inertia producers.
2. Trace wheel, tyre, suspension, structural and collision geometry through moving support, body and world transforms.
3. Audit camera, terrain, geographic and GPS transforms, SDK-facing adapters and mixed precision. Prefer double for physics. Justify float conversions explicitly at GPU, rendering, asset, storage and interoperability boundaries.
4. Document handedness, frames, matrix indexing, multiplication order and quaternion order and composition. Require scale-aware inverse checks, conditioning and explicit invalid-state reports. Use independent analytical or high precision references alongside old code.
5. Gate each subsystem on matched deterministic trajectories, energy and momentum, recordings including legacy playback, live performance and an independent rollback. Review GLM version and [distribution notices](../DEVELOPMENT_ROADMAP.md) for commercial use. No blind type replacement or shared SDK changes.
