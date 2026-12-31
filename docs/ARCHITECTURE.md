# Execution and ownership

The [source map](SOURCE_CODE_MAP.md) indexes implementation files. Trace the application in this order. QtMain.cpp dispatches special test entry points before normal interactive operation. QtGameLoop manages the OpenGL window, elapsed time and paint scheduling. QtSimulatorWindow coordinates world state, diagnostics, video and drawing.

```mermaid
flowchart TD
  Events[Qt events and input devices] --> Update[QtSimulatorWindow onUpdate]
  Update --> Inputs[Sample live inputs and weather]
  Inputs --> World[WorldSystem update]
  World --> Before[JSONRigidBodyCollection before hooks]
  Before --> Select{Playback}
  Select -->|live| Controls[Vehicle controls and force generators]
  Controls --> Recursive[Recursive force frequencies]
  Recursive --> Leaf[Leaf wrench and six DOF update]
  Leaf --> Hyd[Hydraulics and observations]
  Select -->|recorded| Pose[Advance recorded state]
  Pose --> After[After hooks]
  Hyd --> Complete[Complete parent sample after all leaves]
  Complete --> Recording[Record live sample if enabled]
  Recording --> After
  After --> Display[Camera, instruments, effects and diagnostics]
  Display --> GL[OpenGL scene and cockpit]
```

Read the actual hook boundaries before adding code. The diagram shows dependencies. Controllers can prepare state before the live branch. JSONRigidBodyCollection::update runs before hooks, chooses onPlayRecording or onUpdate, then runs after hooks. A before hook must check replay ownership. Recording samples live state. Playback, benchmark, tunnel and export have different update paths. In particular video capture exits ordinary onUpdate early. Keep controls independent of diagnostic refresh.

QtGameLoop::paintGL derives seconds from elapsed nanoseconds and running state. Simulation dt can differ from frame interval and from the leaf interval. Deterministic calibration supplies fixed durations explicitly. Disabling input, pausing, loss of focus and replay have different meanings. Never infer solver rate from display FPS.

```mermaid
flowchart LR
  UI[FCU and F11] --> Commands[Shared commands]
  Commands --> Guidance[AP and thrust requests]
  Pilot[Pilot] --> Arb[Arbitration]
  Guidance --> Arb
  Arb --> Law[Vehicle law and allocation]
  Law --> Act[Surfaces and engine state]
  Act --> Forces[Production forces]
  Terrain[Ground and wind] --> Forces
  Forces --> Physics[Rigid body]
  Physics --> Snapshot[Completed sample]
  Snapshot --> Law
  Snapshot --> Read[FD, displays and recorder]
```

## Lifetime and boundaries

WorldSystem selects the focused body and camera. A collection holds the live set. Vehicle implementations configure mass, mesh, forces and controls. Geometry drives visuals and some authored attachment definitions. A visual LOD swap must never change the physical vehicle. GPS terrain, airport-specific support and circular mesh require explicit local conversion. Environment state supplies simulation-time weather. CameraView and Camera resolve chase, remote, cockpit and handheld transforms after movement. The renderer handles depth, scene, shadows, effects and cached overlays.

Keep Qt event, simulation sample publication and GL context ownership explicit. Isolated calibration or asynchronous trim can outlive a reset. Invalidate prior requests, detach old UI and input references, clear overrides, restore the correct airport, focus and initial state, then reacquire measurements. Do not mutate live objects from worker copies. Release GL resources with the owning context current.

AirbusRuntimeAlphaProtectionFix CrashRootCauseReport records two different faults. On F7, destruction of isolated trim collections cleared shared RigidBodyMeshManager entries, leaving a live Heathrow circular-runway mesh dangling during depth rendering. Respect ownership in JSONRigidBodyCollection::unLoadAll. Delaying a callback alone cannot protect that mesh. A380 shutdown with F11 exposed a Qt timer wrapper destruction fault in FramePerformance. Allocate raw queries on demand and release generated IDs before context loss. Recheck F7 while rendering shadows and close with diagnostics open after lifetime changes.

Recording occurs inside JSONRigidBody::onUpdate after _integration.finish and publication of world load, before collection after hooks and instrument rendering. recordCalibrationPose is a separate explicit fixture path. Do not record a second live sample from paint.
