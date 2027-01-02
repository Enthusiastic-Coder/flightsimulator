# Searchable source map

## Stage 4G-C2 • 2027-01-02

AeroFlowPanel and AeroFlowDisplay handle sections, coverage, projection and picking. TunnelSections.h derives from tools/section_fit.py measurements. VirtualWindTunnel.inl implements balanceFlight. GeometryStudy.inl exports residuals, derivative probes and isolated ablations. TrackerAirbusRigidBody owns profile identity. See [equilibrium and laboratory guide](physics/GEOMETRY_C2.md).

## Stage 4G-C • 2027-01-02

GeometryStudy.inl uses FlightCalibration.cpp and VirtualWindTunnel.inl. AeroFlowPanel.cpp and AeroFlowDisplay.cpp control the F11 preview. tools/measure_sections.py measures OBJ stations. See [geometry and wind tunnel](physics/GEOMETRY_STUDY.md).


## Stage 4G-B • 2027-01-02

[Longitudinal recovery](systems/LONGITUDINAL_RECOVERY.md) maps the AirbusFlightControl.h study, TrackerAirbusRigidBody.cpp trim arbitration, AirbusAutothrust.h floor, F11 selector and AirbusFlightControlCalibration.inl branches.


## Stage 4G experimental review

ForceMeasurement.h accumulates leaf readings. JSONRigidBody.cpp observes source contributions. TrackerAirbusRigidBody selects feedback before the existing Normal Law update. AerodynamicDiagnosticsWindow.cpp owns the F11 selector. tests/ForceMeasurementTest.inl, tests/FeedbackShadow.h, tests/ForceMeasurementTrace.inl and tests/AirbusAutothrustCalibration.inl supply analytical, identical-state and flight comparisons.

## 4F-K3A experimental review

IntegratedContact.h handles the diagnostic block and discrete work. StaticSupport.h captures prescribed-load iteration failures. QtMain.cpp dispatches lab switches. AirbusTrimPhaseCalibration.inl forks after a deterministic prefix. JSONRigidBody.cpp records the manifold and domain exit. tests/CorrectionFixture.inl and tests/IntegratedContactTest.inl exercise the candidates.

## SDK-M1 review

SDK include/jibbs/matrix/Matrix3x3.h provides TryInverse. tests/MathPolicy.inl owns the historical comparator. See [consumer map](next-stage/SDK_M1_BRIEF.md).

## Stage 4F-K3 review

IntegratedContact.h owns the B3/B4 implicit normal response. MechanicalTravel.h maps the frozen strut and swept hull rows. JSONRigidBody.cpp passes leaf duration. ImpactExperiment.h and QtMain.cpp restrict selection to calibration. tests/ComplianceFixture.inl checks duration and coupled loads. AerodynamicDiagnosticsWindow.cpp contains the isolated F11 comparison.

## Stage 4F-K2

SimulationTiming.h owns credit arithmetic, CLI parsing and recording scope. PresentationPose.h owns render-only snapshots. QtMain.cpp, QtGameLoop, QtSimulatorWindow, JSONRigidBody, DataRecorder and AerodynamicDiagnosticsWindow connect them. See [timing](physics/SUSPENSION_TIMING.md), tests/TimingFixture.inl, tests/RuntimeCircle.inl and tests/SuspensionRuntime.inl.

## Startup and production maths • 4F-K1

QtMain.cpp parses --physics before startup. PhysicsKernel.h selects profiles and advances GLM angular state. PhysicsMath.h owns named conversions and factored inversion. RigidBody.cpp owns pair validation, cache, translation and dynamics. JSONRigidBody.cpp reuses the cache. RotationStudy.h scopes overrides. AerodynamicDiagnosticsWindow.cpp publishes F11 status. tests/ProductionPhysics.inl exercises dispatch, inverse, recovery, reset and cost. RuntimeLifecycleSmoke.h and RuntimeCircle.inl contain scripted probes.

[4F-J2](physics/MECHANICAL_TRAVEL.md) uses MechanicalTravel.h for frozen comparisons, IntegratedContact.h for stop impulses and JSONRigidBody.cpp for routing. AirbusTrimPhaseCalibration.inl records WH leaves. tests/MechanicalReport.py reduces closed experimental logs. tests/RuntimeCircle.inl adds long fitted SR22 cases.

Relative paths at 47a9da4. Headings give the subsystem and typical direction of control or data flow with verification points. Rows list declaration and implementation together, then searchable identifiers extracted from the indicated files. Header-only logic can own production behaviour. Names include helpers and local types. Line numbers drift, so search the symbol within its file. For invocation see [tests](calibration/TEST_INVENTORY.md) and [architecture](ARCHITECTURE.md).

## Startup, timing and vehicle lifecycle

Qt main → game loop → window → world → collection. Check pause and reset via F11 and RuntimeLifecycleSmoke.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`QtMain.cpp`|—|`main`|
|`QtGameLoop.h`, `QtGameLoop.cpp`|`QtGameLoop`|`mouseControlNeutral`, `onUpdate`, `onRender`, `paintGL`, `QtGameLoop::paintGL`, `run`, `resetTimer`, `setFramePerSecond`|
|`QtSimulatorWindow.h`, `QtSimulatorWindow.cpp`|`QtSimulatorWindow`, `TrackerAirbusRigidBody`, `AudiA8RigidBody`, `AircraftCarrierJSONRigidBody`, `SR22RigidBody`|`QtSimulatorWindow::onUpdate`, `toggleFlightRecording`, `manualWxWind`, `mouseControlNeutral`, `onUpdate`, `onRender`, `wheelEvent`, `RenderScene`|
|`WorldSystem.h`, `WorldSystem.cpp`|`WorldSystem`, `RunwayMeshObject`, `CameraMode`, `ReplayCameraState`, `GroundSpawn`|`WorldSystem::update`, `captureReplayCamera`, `restoreReplayCamera`, `applyGroundSpawn`, `unloadAirportScene`, `update`, `loadBodyRecorderedData`, `focusReplayVehicle`|
|`JSONRigidBodyCollection.h`, `JSONRigidBodyCollection.cpp`|`JSONRigidBodyCollection`, `Renderer`|`loadBodyRecorderedData`, `update`, `Render`, `RenderForceGenerators`, `focusReplayVehicle`, `persistWriteState`, `getHeightFromPosition`, `onMouseWheel`|
|`JSONRigidBodyBuilder.h`, `JSONRigidBodyBuilder.cpp`|`JSONRigidBodyBuilder`, `HotMoveableList`|`load`, `JSONRigidBodyBuilder::load`, `HotMoveableListSort`, `build`, `parseQuad`, `parseVector`, `parseUV`, `parseNumber`|
|`EnvironmentalClock.h`, `EnvironmentalClock.cpp`|`EnvironmentalClock`, `SkyConditions`|`utc`, `isLive`, `selectLive`, `selectUtc`, `selectTime`, `save`, `restore`, `angle`|

## Solver and measurement

Collection → JSON body → generators → leaf integration. Compare ForceMeasurement, StructuralContact and F11 load channels.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`JSONRigidBody.h`, `JSONRigidBody.cpp`|`JSONRigidBody`, `AeroFlow`, `MeshModel`, `Weather`, `ForceGroup`|`JSONRigidBody::onUpdateFinal`, `JSONRigidBody::onUpdateHelper`, `JSONRigidBody::onUpdate`, `addForceGenerator`, `loadRecorder`, `setRecorderHook`, `sampleMouseJoystick`, `onPlayRecording`|
|`GSForceGenerator.h`, `GSForceGenerator.cpp`|`GSForceGenerator`, `JSONRigidBody`, `WorldSystem`, `GSRigidBody`, `PivotObject`|`onApplyForce`, `setRecorderHook`, `drawForceGenerator`, `applyTransform`, `setLengthForceLines`, `GSForceGenerator::drawForceGenerator`, `GSForceGenerator::onApplyForce`, `GSForceGenerator::onInitialise`|
|`ForceGenerator.h`, `ForceGenerator.cpp`|`ForceGenerator`|`onApplyForce`, `onBeforeUpdate`, `onAfterUpdate`, `applyForce`, `getAppliedForce`, `ForceGenerator::onBeforeUpdate`, `ForceGenerator::onAfterUpdate`, `ForceGenerator::applyForce`|
|`ReferenceFrame.h`, `ReferenceFrame.cpp`|`ReferenceFrame`, `VirtualType`, `GPSReferenceFrame`, `VirtualRigidBodyReferenceFrame`|`updateEuler`, `ReferenceFrame::updateEuler`, `GPSReferenceFrame::updateEuler`, `toVirtual`, `toReal`, `switchModes`, `toggleFrame`, `resetFrame`|
|`GravityForceGenerator.h`, `GravityForceGenerator.cpp`|`GravityForceGenerator`|`onBeforeUpdate`, `onApplyForce`, `GravityForceGenerator::onBeforeUpdate`, `GravityForceGenerator::onApplyForce`|
|`RigidBody.h`, `RigidBody.cpp`|`RigidBody`, `Particle`|`RigidBody::applyForce`, `RigidBody::update`, `getForce`, `setForce`, `applyForce`, `update`, `Height`, `Particle::getForce`|
|`ForceMeasurement.h`|`ForceMeasurement`, `Feedback`, `WorldWrench`, `BodyWrench`, `Sample`|`label`, `bodyAt`, `validRotation`, `finiteVector`, `normal`, `begin`, `leaf`|
|`StepImpulseAudit.h`|`StepImpulseAudit`, `Branch`|—|

## Sectional aerodynamics and actuators

Aircraft → force generator → element → subelement → captured load. Compare VirtualWindTunnel, strip diagnostics and flight calibration.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`AeroForceGenerator.h`, `AeroForceGenerator.cpp`|`AeroForceGenerator`, `AeroSectionSubElementForceGenerator`, `SectionCoefficients`|`drawForceGenerator`, `setRecorderHook`, `onApplyForce`, `invalidateApplySchedule`, `clearControlSurface0`, `setControlSurface0`, `setGroundEffectSampler`, `addGroundEffectLoad`|
|`AeroSectionForceGenerator.h`, `AeroSectionForceGenerator.cpp`|`AeroSectionForceGenerator`, `AeroForceGenerator`, `AeroControlSurface`, `AeroPivotObject`, `AeroPivotRTAdjustorComponent`|`drawForceGenerator`, `setRecorderHook`, `addControlSurface`, `controlSurfaceN`, `applyTransform`, `AeroSectionForceGenerator::onElementsChanged`, `AeroSectionForceGenerator::getEfficiency`, `AeroSectionForceGenerator::drawForceGenerator`|
|`AeroSectionElementForceGenerator.h`, `AeroSectionElementForceGenerator.cpp`|`AeroSectionElementForceGenerator`, `AeroSectionForceGenerator`|`drawForceGenerator`, `AeroSectionElementForceGenerator::onElementsChanged`, `AeroSectionElementForceGenerator::drawForceGenerator`, `onElementsChanged`|
|`AeroSectionSubElementForceGenerator.h`, `AeroSectionSubElementForceGenerator.cpp`|`AeroSectionSubElementForceGenerator`, `AeroSectionElementForceGenerator`, `AeroControlSurfaceBoundary`, `AeroControlSurface`, `SpoilerBinding`|`addControlSurfaceReference`, `transferControlSurface`, `onApplyForce`, `drawForceGenerator`, `setRecorderHook`, `controlArea`, `AeroSectionSubElementForceGenerator::parent`, `AeroSectionSubElementForceGenerator::addControlSurfaceReference`|
|`AoaClData.h`, `AoaClData.cpp`|`AoaClData`, `DATA`, `Knot`|`load`, `loadTabulated`, `blend`, `AoaClData::load`, `AoaClData::loadTabulated`, `AoaClData::blend`, `ClCdCm`, `output`|
|`SweptWingAerodynamics.h`|`SweptWingAerodynamics`, `LiftModel`|`attachedSlope`, `liftCoefficient`|
|`AeroControlSurface.h`, `AeroControlSurface.cpp`|`AeroControlSurface`, `AeroSectionSubElementForceGenerator`, `AeroSectionForceGenerator`|`setRecorderHook`, `AeroControlSurface::setParent`, `AeroControlSurface::parent`, `AeroControlSurface::add`, `AeroControlSurface::includePanel`, `AeroControlSurface::preservePanelNeutralNormals`, `AeroControlSurface::setDeflection`, `AeroControlSurface::getDeflection`|
|`Hydraulics.h`, `Hydraulics.cpp`|`Hydraulics`, `AeroControlSurface`, `Command`|`update`, `Hydraulics::update`, `getDeflection`, `setResponseRate`, `setDeflection`, `clearDeflection`, `Hydraulics::getDeflection`, `Hydraulics::setResponseRate`|
|`AerodynamicDiagnostics.h`, `AerodynamicDiagnostics.cpp`|`ForceGroup`, `DiagnosticWrench`, `DiagnosticComponent`, `AerodynamicSnapshot`, `GSRigidBody`|`resolveComponents`, `finishStep`, `AerodynamicCapture::worldWrench`, `AerodynamicCapture::finishGenerator`, `AerodynamicCapture::addGearDrag`, `AerodynamicCapture::addPanel`, `AerodynamicCapture::resolveComponents`, `AerodynamicCapture::finishStep`|

## Air data and atmosphere

Environment → sampled wind → local airspeed → envelope. Check AtmosphericWind and F11 Atmosphere.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`AirProperties.h`, `AirProperties.cpp`|`AirProperties`|`CalculateVSI`, `AirProperties::CalculateVSI`, `Density`, `SpeedOfSound`, `GeoPotential`, `Pressure`, `TAS`, `Airspeed`|
|`Weather.h`, `Weather.cpp`|`Weather`, `Atmosphere`, `Source`, `WindLayer`, `Gust`|`sample`, `meanWindWorld`, `hasWind`, `Field::meanWindWorld`, `Field::sample`, `crabHeading`, `configure`, `setSurfaceReport`|
|`EnvironmentWeather.h`, `EnvironmentWeather.cpp`|`EnvironmentWeather`, `CloudLayer`, `WeatherConditions`, `Profile`, `Area`|`surfaceWind`, `decodeSurfaceWind`, `update`, `EnvironmentWeather::surfaceWind`, `EnvironmentWeather::decodeSurfaceWind`, `EnvironmentWeather::update`, `coverageFor`, `conditions`|
|`AtmospherePersistence.h`|`Atmosphere`|`windVectorJson`, `windVectorFromJson`, `settingsJson`, `settingsFromJson`|
|`FlightEnvelopeSpeeds.h`, `FlightEnvelopeSpeeds.cpp`|`SpeedTapeEnvelope`, `Manoeuvre`, `FlightEnvelope`, `Aircraft`, `State`|`valid`, `maximumSpeed`, `setAlphaEnvelope`, `FlightEnvelope::calibratedKnots`, `FlightEnvelope::valid`, `FlightEnvelope::liftSpeed`, `FlightEnvelope::maximumSpeed`, `FlightEnvelope::setAlphaEnvelope`|
|`A320FlightEnvelope.cpp`|`A320FlightEnvelope`|`actualProgress`|
|`A380FlightEnvelope.cpp`|`Configuration`|`A380FlightEnvelope::calculate`, `estimatePeakLift`|

## Airbus geometry and loading

World → vehicle configuration → aerodynamic corrections and support. Check MassProperties and clean, high lift, gear and trim sweeps.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`TrackerAirbusRigidBody.h`, `TrackerAirbusRigidBody.cpp`|`TrackerAirbusRigidBody`, `LandingGearState`, `AeroForceGenerator`, `IWeather`, `FlightControlSurfaces`|`onBeforeUpdate`, `setFlightControlSettings`, `readFlightControlPreferences`, `saveFlightControlPreferences`, `setFlightControlPilot`, `flightControlParameters`, `updateSpoilerScheduling`, `setSpoilerRollInputRange`|
|`BA320RigidBody.h`, `BA320RigidBody.cpp`|`A320TrimCondition`, `A320TrimPoint`, `BAAirbus320CustomForceGenerator`, `A320WakeWing`, `A320HighLiftConfig`|`onApplyForce`, `setRecorderHook`, `clearManualPitchInput`, `update`, `onMouseWheel`, `updateCameraView`, `applyBrakes`, `applyPower`|
|`BA380RigidBody.h`, `BA380RigidBody.cpp`|`BAAirbus380CustomForceGenerator`, `A380HighLiftWing`, `BAAirbus380JSONRigidBody`, `AileronState`|`onApplyForce`, `setRecorderHook`, `useLegacyRightWingRecorder`, `onBeforeUpdate`, `update`, `onMouseWheel`, `applyBrakes`, `updateCameraView`|
|`A320CleanAerodynamics.h`|`A320CleanAerodynamics`|—|
|`A320HighLiftReference.h`|`A320HighLiftReference`, `Configuration`, `Coefficients`|`evaluate`, `interpolate`, `smooth`|
|`A320HighLiftAerodynamics.h`|`A320HighLiftAerodynamics`, `SpanBand`, `Effect`|`evaluate`, `coverage`|
|`A380CleanAerodynamics.h`|`A380CleanAerodynamics`, `Stage`, `AirframeEffects`|`legacyLift`|
|`A380HighLiftAerodynamics.h`|`A380HighLiftAerodynamics`, `SpanRange`, `Strip`, `Calibration`, `Device`|`apply`, `coverage`, `smoothRamp`|
|`A380GearAerodynamics.h`|`A380GearAerodynamics`, `Assembly`|`effectiveArea`|
|`AircraftMassProperties.h`|`MassProperties`, `Aircraft`, `Distribution`, `Profile`, `Loading`|`testMasses`, `loading`, `profile`, `name`, `box`|
|`MassProperties.h`|`MassProperties`, `PrincipalInertia`, `State`, `Component`|`diagonal`, `finite`, `fromColumns`, `parallelAxis`, `principal`, `realizable`, `rotatedInertia`, `conventional`|
|`AircraftLandingGear.h`|`AircraftLandingGear`, `LandingGearState`|`setRecorderHook`, `update`, `downLocked`, `upLocked`, `toggle`, `reset`|

## Power and propeller

Vehicle → engine response → attachment forces. Check Engines, SR22 Stage 2 and HarrierPropulsion.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`A320EngineModel.h`, `A320EngineModel.cpp`|`A320EngineModel`|`advance`, `TurbofanDynamics::idle`, `A320EngineModel::advance`, `TurbofanDynamics::advance`|
|`AircraftEngineForceGenerator.h`, `AircraftEngineForceGenerator.cpp`|`AircraftEngineForceGenerator`, `AircraftEnginePivotObject`, `ThrustResponse`, `TurbofanInverse`|`applyTransform`, `setRecorderHook`, `hookA320EngineRecorder`, `hookTurbofanRecorder`, `onApplyForce`, `updateRotorVelPos`, `AircraftEngineForceGenerator::engineProfile`, `AircraftEngineForceGenerator::onApplyForce`|
|`EngineResponse.h`|—|`advanceEngineResponse`|
|`TurbofanDynamics.h`|`TurbofanDynamics`, `Spool`, `Profile`, `State`|`advance`|
|`SR22RigidBody.h`, `SR22RigidBody.cpp`|`SR22RigidBody`, `CalibrationStage`, `Propeller`, `AirframeDrag`, `Wing`|`renderMesh`, `updateCameraView`, `update`, `onMouseWheel`, `applyBrakes`, `setRecorderHook`, `onApplyForce`, `orderForceGroup`|
|`SR22Reference.h`|`SR22Reference`, `Config`, `Coefficients`|`evaluate`, `updateFlap`, `mix`, `smooth`, `clMax`, `thrust`, `advancePropeller`|
|`SR22Propeller.h`|`SR22Propeller`, `EngineMode`, `State`, `Loads`, `Strip`|`bladeLoads`, `evaluate`, `powerCommand`, `governorOmega`, `netTorque`, `advance`, `settle`|

## Harrier

Vehicle → assistance → limited bleed and vectoring. Check Harrier stage tests and F11 thrust.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`HarrierRigidBody.h`, `HarrierRigidBody.cpp`|`HarrierCustomForceGenerator`, `HarrierJSONRigidBody`, `SurfaceGeometry`, `HA`|`onApplyForce`, `onMouseWheel`, `updateCameraView`, `update`, `setReactionPilotInput`, `transitionLoadedWheels`, `renderMesh`, `hookAdditionalReplayChannels`|
|`HarrierProfileDrag.h`|`HarrierProfileDrag`|`coefficient`|
|`HarrierConventionalAerodynamics.h`|`HarrierConventionalAerodynamics`, `Surface`, `Coefficients`|`smoothTransition`, `incidence`, `circulationWeight`, `coefficients`|
|`HarrierReactionControl.h`|`HarrierReactionControl`, `AxisDemand`|`demand`, `speedGate`, `budgetScale`|
|`HarrierAssistance.h`|`HarrierAssistance`, `Mode`, `Output`, `Controller`|`finite`, `rotationError`, `rotation`, `reset`, `releaseOuterReference`, `managedScale`|
|`HarrierHover.h`|`HarrierHover`, `Mode`, `Status`, `Settings`, `Ground`|`needsStep`, `horizontalControl`, `isHorizontal`, `horizontal`, `bounded`, `approach`, `reset`, `suspend`|
|`HarrierTransition.h`|`HarrierTransition`, `Mode`, `Axis`, `State`, `Timing`|`modeLabel`, `allocate`, `smooth`|
|`HarrierGroundEffect.h`|`HarrierGroundEffect`, `Surface`, `WingLoad`|`smoothBlend`, `inducedDragReduction`|
|`AircraftEngineNozzleBleeder.h`, `AircraftEngineNozzleBleeder.cpp`|`AircraftEngineNozzleBleeder`, `AircraftEngineNozzleFeeder`, `ReactionLoad`|`updateNozzleAngle`, `onApplyForce`, `AircraftEngineNozzleBleeder::onApplyForce`, `forceApplied`, `AircraftEngineNozzleBleeder::updateNozzleAngle`, `setDirection`, `setFixedDirection`, `setDw`|
|`AircraftEngineNozzleFeeder.h`, `AircraftEngineNozzleFeeder.cpp`|`AircraftEngineNozzleFeeder`, `AircraftEngineNozzleBleeder`, `ReactionState`, `R`, `T`|`setReactionInput`, `clearAssistanceForReplay`, `transitionNeedsInput`, `onApplyForce`, `AircraftEngineNozzleFeeder::setReactionInput`, `AircraftEngineNozzleFeeder::clearAssistanceForReplay`, `AircraftEngineNozzleFeeder::mainDirection`, `AircraftEngineNozzleFeeder::onApplyForce`|

## Suspension, brake, structural and wheel reactions

Audi or aircraft → spring generators → support and friction → wrench. Check GroundPhysics, TyreStudy, WheelBalance and F11 grip.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`AudiA8RigidBody.h`, `AudiA8RigidBody.cpp`|`AudiA8RigidBody`, `QPointF`, `BrakeInput`, `DriverState`, `DriveControls`|`AudiA8RigidBody::applyBrakes`, `updateCameraView`, `applyBrakes`, `brakesSelected`, `clearDriveInput`, `onApplyForce`, `setUpForceGenerators`, `applyTransform`|
|`SpringForceGenerator.h`, `SpringForceGenerator.cpp`|`SpringForceGenerator`, `Observation`, `SpringPivotObject`|`setRecorderHook`, `onApplyForce`, `Height`, `applyTransform`, `SpringForceGenerator::spring`, `SpringForceGenerator::reset`, `SpringForceGenerator::Height`, `SpringForceGenerator::setRecorderHook`|
|`WheelSpringForceGenerator.h`, `WheelSpringForceGenerator.cpp`|`WheelSpringForceGenerator`, `WheelSpringPivotObject`|`onBeforeUpdate`, `onApplyForce`, `applyTransform`, `WheelSpringForceGenerator::onBeforeUpdate`, `WheelSpringForceGenerator::onApplyForce`, `WheelSpringForceGenerator::WheelSpringPivotObject::applyTransform`|
|`AeroWheelSpringForceGenerator.h`, `AeroWheelSpringForceGenerator.cpp`|`AeroWheelSpringForceGenerator`|`onApplyForce`, `AeroWheelSpringForceGenerator::onApplyForce`, `AeroWheelSpringForceGenerator::setExtendedDragArea`, `AeroWheelSpringForceGenerator::setGearContactEnabled`, `setGearContactEnabled`, `setExtendedDragArea`, `setGearDeployment`|
|`SpringModel.h`, `SpringModel.cpp`|`SpringModel`, `DrivingState`, `LegacyLoadSample`, `TyreContact`|`SpringModel::update`, `SpringModel::updateAircraftContact`, `calculateSpringConstant`, `springForce`, `staticCompressionLoad`, `setLegacyLoadSample`, `unloadedLength`, `getMaxFrictionForce`|
|`AircraftWheelContact.h`|`AircraftWheel`, `Parameters`, `Contact`, `LoadTerms`|`compliantLoad`, `normalLoad`, `resolveTyre`, `normal`, `longitudinalGrip`|
|`AircraftWheelStaticSupport.h`|`AircraftWheel`, `StaticSupportMode`, `StaticSupport`|`staticSupport`|
|`StructuralContact.h`|`StructuralContact`, `Response`, `Study`|`evaluate`|
|`WheelStudy.h`|`WheelStudy`, `Basis`, `Solution`, `Sample`|`brake`, `slip`, `angle`, `solve`|
|`GroundExperiment.h`|`GroundExperiment`, `Inputs`|—|

## Terrain and ring

Support query → local triangle → height and normal. Check CircularSurface and F11 lane placement.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`CircularRunwayRigidBody.h`, `CircularRunwayRigidBody.cpp`|`CircularRunwayRigidBody`|`getHeightFromPosition`, `CircularRunwayRigidBody::getHeightFromPosition`|
|`CircularSurface.h`|`CircularSurface`, `Hit`|`contactFrame`, `origin`, `local`, `triangle`, `query`, `vertices`, `centre`, `layout`|
|`CircularTelemetry.h`|`CircularSurface`, `Reading`, `Wheel`|—|
|`GPSTerrainData.h`, `GPSTerrainData.cpp`|`GPSTerrainData`|`GPSTerrainData::GetMaxDistance`, `GPSTerrainData::GetDimensions`, `GPSTerrainData::operator`, `GPSTerrainData::GetGroundVertex`, `GPSTerrainData::GetIndex`, `GPSTerrainData::GetLocation`, `GPSTerrainData::Build`, `Build`|
|`HeightTerrainData.h`, `HeightTerrainData.cpp`|`HeightTerrainData`|`HeightTerrainData::GetLocation`, `HeightTerrainData::operator`, `HeightTerrainData::GetDimensions`, `HeightTerrainData::GetDimCoord`, `HeightTerrainData::interpolateZ`, `GetLocation`, `operator`, `GetDimensions`|
|`SceneryManager.h`, `SceneryManager.cpp`|`SceneryManager`, `WorldSystem`|`getHeightFromPosition`, `SceneryManager::getHeightFromPosition`, `flatGradientFromGPSDiff`|
|`AircraftCarrierRigidBody.h`, `AircraftCarrierRigidBody.cpp`|`AircraftCarrierCustomForceGenerator`, `AircraftCarrierJSONRigidBody`|`onApplyForce`, `update`, `onMouseWheel`, `getHeightFromPosition`, `UpdatePlane`, `AircraftCarrierCustomForceGenerator::onApplyForce`, `AircraftCarrierJSONRigidBody::update`, `AircraftCarrierJSONRigidBody::onMouseWheel`|

## Airbus control and allocation

Tracker body → Normal Law → trim and actuators. Check AirbusFlightControl and F11 limits.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`AirbusFlightControl.h`|`AirbusFBW`, `Law`, `Phase`, `Settings`, `Axes`|`approach`, `ramp`, `lerp`, `filter`, `stick`, `reset`, `inhibit`, `holdTarget`|
|`AirbusAlphaCalibrationData.h`|`FlightEnvelope`, `Boundary`|—|
|`AirbusAutomaticPitchTrim.h`|`AirbusAutoTrim`, `Status`, `Parameters`, `Input`, `Diagnostic`|`statusName`, `reset`, `setClearance`|
|`AirbusFlare.h`|`AirbusFlare`, `Mode`, `Parameters`, `Input`, `Diagnostic`|`modeName`|
|`AirbusSpoilerController.h`|`AirbusSpoilers`, `Schedule`, `MainContact`, `Conditions`, `GroundStatus`|`toggleDiagnosticSpeedbrake`, `any`, `both`, `setRollDemand`, `rollDemand`, `toggleDiagnosticSide`, `toggleDiagnosticDump`, `diagnosticActive`|
|`AirbusSpoilerAerodynamics.h`|`AirbusSpoilers`, `Mode`, `Parameters`, `Group`, `Increment`|`evaluate`|
|`A380AileronSchedule.h`|`A380Ailerons`, `Limits`, `Allocation`, `WingAllocation`|`virtualTravel`, `transition`, `schedule`, `allocate`, `distribute`|

## Automation

FCU or F11 → arbitration → path or speed → law or engines. AirbusFCU, AirbusGuidance, AirbusAutopilot and AirbusAutothrust tests.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`AirbusFCU.h`|`AirbusFCU`, `Targets`, `Panel`|`step`, `set`, `disable`|
|`AirbusAvionics.h`|`AirbusFCU`|`field`, `press`, `warning`, `presentState`, `present`|
|`AirbusAutopilot.h`|`AirbusAP`, `SelectedTargets`, `Configuration`, `Reference`, `Mode`|`alphaReason`, `guidance`, `active`, `requested`, `select`, `reset`, `disconnect`, `request`|
|`AirbusGuidance.h`|`AirbusAP`, `Lateral`, `Vertical`, `Navigation`, `GuidanceParameters`|`update`, `trackValid`, `bearing`, `difference`, `usesTrack`, `slew`, `selected`, `select`|
|`AirbusAutothrust.h`|`AirbusAT`, `Mode`, `Sample`, `Options`, `Diagnostic`|`update`, `active`, `requested`, `disconnect`, `select`|

## Cockpit and input

Window → commands and instruments. Check RuntimeFCU and manual override traces.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`AirbusCockpitDisplays.h`, `AirbusCockpitDisplays.cpp`|`AirbusCockpitDisplays`, `Statistics`, `Entry`|`initialise`, `release`, `invalidate`, `ready`, `ensureSide`, `refreshRate`, `setRefreshRate`, `save`|
|`PfdRenderer.h`, `PfdRenderer.cpp`|`PfdRenderer`, `QPainter`, `QRect`, `QRectF`, `FlightDirectorIndication`|`update`, `render`, `FlightDirectorIndication::update`, `PfdRenderer::render`, `PfdRenderer::drawInnerBankAngleMarkers`, `PfdRenderer::drawBankAngleMarkers`, `PfdRenderer::drawAttitudeIndicator`, `PfdRenderer::drawFixedWings`|
|`NavigationDisplayRenderer.h`, `NavigationDisplayRenderer.cpp`|`NavigationDisplayRenderer`, `QPainter`, `QRectF`, `NdParameters`|`render`, `NavigationDisplayRenderer::render`, `label`|
|`EngineDisplayRenderer.h`, `EngineDisplayRenderer.cpp`|`EngineDisplayRenderer`, `QPainter`, `EngineDisplayReading`, `EngineDisplaySet`, `Layout`|`render`, `EngineDisplayRenderer::render`, `dialAngle`, `label`, `digitalValue`, `drawN1`, `drawHighLift`, `drawFourEngines`|
|`ThrottleQuadrantRenderer.h`, `ThrottleQuadrantRenderer.cpp`|`ThrottleQuadrantRenderer`, `QPainter`, `ThrottleQuadrantParameters`|`controlBounds`, `render`, `ThrottleQuadrantRenderer::controlBounds`, `ThrottleQuadrantRenderer::commandAt`, `ThrottleQuadrantRenderer::render`, `commandAt`, `leverY`, `drawLabel`|
|`InstrumentOverlay.h`, `InstrumentOverlay.cpp`|`InstrumentOverlay`, `QPainter`, `Gesture`|`paintChrome`, `InstrumentOverlay::paintChrome`, `reset`, `interacting`, `visible`, `toggle`, `bounds`, `displayRect`|
|`SR22CockpitRenderer.h`, `SR22CockpitRenderer.cpp`|`SR22CockpitRenderer`, `QPainter`, `SR22CockpitParameters`|`render`, `SR22CockpitRenderer::render`, `label`, `frame`, `attitude`, `tape`, `compass`, `primary`|
|`MouseJoystickInput.h`|`MouseJoystickInput`, `MouseJoystickProfile`, `MouseFlightMode`, `MouseJoystickAxes`, `RelativeMouseSettings`|`decay`, `defaultsFor`, `mapAxis`, `MouseJoystickSettings::defaultsFor`|
|`Win32JoystickSystem.h`, `Win32JoystickSystem.cpp`|`Win32JoystickSystem`|`joyUpdate`, `Win32JoystickSystem::joyUpdate`, `joyInit`, `isAvailable`, `joyGetX`, `joyGetY`, `joyGetZ`, `joyGetR`|
|`SimulatorShortcuts.h`|`SimulatorShortcuts`|—|

## Camera, geometry, LOD and drawing

Window → view and scene → GPU. Check F11 performance, forced levels and capture comparisons.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`Camera.h`, `Camera.cpp`|`Camera`, `FlightRecorder`, `HandheldTarget`|`onUpdate`, `sampleHandheldTarget`, `Camera::onUpdate`, `Camera::sampleHandheldTarget`, `Camera::renderView`, `moveForwards`, `moveUp`, `incrOrientation`|
|`CameraView.h`, `CameraView.cpp`|`CameraView`|`persistWriteState`, `CameraView::persistWriteState`, `setDescription`, `setPosition`, `setOrientation`, `setZoom`, `setSmoothMode`, `setFixedTrackingMode`|
|`CameraViewProvider.h`, `CameraViewProvider.cpp`|`CameraViewProvider`|`updateCameraView`, `persistWriteState`, `CameraViewProvider::updateCameraView`, `CameraViewProvider::persistWriteState`, `selectView`, `nextView`, `prevView`, `curViewIdx`|
|`ObjMeshRigidBody.h`, `ObjMeshRigidBody.cpp`|`ObjMeshRigidBody`, `LegacyGeometry`|`loadVisualMesh`, `renderMesh`, `ObjMeshRigidBody::loadVisualMesh`, `ObjMeshRigidBody::renderBounds`, `ObjMeshRigidBody::renderMesh`, `initialiseGeometry`, `releaseGraphics`, `ObjMeshRigidBody::initialiseGeometry`|
|`TrackerAircraftExterior.h`, `TrackerAircraftExterior.cpp`|`TrackerAircraftExterior`, `Renderer`, `QOpenGLShaderProgram`, `JSONRigidBody`, `AircraftSpotlight`|`cycleForcedLod`, `render`, `renderLights`, `isLoading`, `loading`, `applyMotion`, `TrackerAircraftExterior::cycleForcedLod`, `TrackerAircraftExterior::render`|
|`AircraftObjMesh.h`, `AircraftObjMesh.cpp`|`Renderer`, `AircraftObj`, `Part`, `Geometry`, `Model`|`upload`, `Model::upload`, `bind`, `draw`, `release`, `Model::bind`, `Model::draw`, `Model::release`|
|`RigidBodyMeshManager.h`, `RigidBodyMeshManager.cpp`|`RigidBodyMeshManager`, `MeshModel`|`unLoadAll`, `RigidBodyMeshManager::unLoadAll`, `get`, `addModel`, `referenceModel`, `RigidBodyMeshManager::get`, `RigidBodyMeshManager::addModel`, `RigidBodyMeshManager::referenceModel`|
|`MeshModel.h`, `MeshModel.cpp`|`MeshModel`|`Render`, `RenderIndex`, `MeshModel::Render`, `MeshModel::RenderIndex`, `getName`, `size`, `getTextureIdx`, `InFrustum`|
|`TextureManager.h`, `TextureManager.cpp`|`QOpenGLTexture`, `OpenGLTextureManager`, `MapEntry`|`get`, `release`, `OpenGLTextureManager::get`, `OpenGLTextureManager::release`, `OpenGLTextureManager::getImage`|
|`OpenGLRenderer.h`, `OpenGLRenderer.cpp`|`OpenGLRenderer`, `QOpenGLTexture`, `QOpenGLBuffer`, `QOpenGLShaderProgram`, `FramePerformance`|`Render`, `Renderer::useProgram`, `Renderer::releaseProgram`, `Renderer::progId`, `Renderer::Render`, `Renderer::countDraw`, `Renderer::bindMaterial`, `Renderer::bindTexture`|
|`OpenGLPipeline.h`, `OpenGLPipeline.cpp`|`OpenGLPipeline`, `QOpenGLShaderProgram`, `OpenGLMatrixStack`|`ApplyShadowModelMatrix`, `LoadIdentity`, `applyScreenProjection`, `ApplyMaterialToShader`, `ApplyLightToShader`, `ApplyLightBPMV`, `OpenGLMatrixStack::ApplyShadowModelMatrix`, `OpenGLMatrixStack::LoadIdentity`|
|`OpenGLFrameBuffer.h`, `OpenGLFrameBuffer.cpp`|`OpenGLFrameBuffer`|`attachDepthRenderBuffer`, `attachStencilRenderBuffer`, `OpenGLFrameBuffer::attachDepthRenderBuffer`, `OpenGLFrameBuffer::attachStencilRenderBuffer`, `generate`, `bind`, `unbind`, `attachColorTexture2D`|
|`FramePerformance.h`, `FramePerformance.cpp`|`FramePerformance`, `Sample`, `InstrumentCache`, `Scope`, `Segment`|`recordPhysics`, `recordView`, `recordContext`, `recordLod`, `recordInstrument`, `recordInstrumentCache`, `recordDraw`, `recordTexture`|
|`QtSimulatorBenchmark.cpp`|`Test`, `Result`, `QtSimulatorWindow`, `Phase`|`QtSimulatorWindow::startPerformanceBenchmark`, `QtSimulatorWindow::startBenchmarkCase`, `QtSimulatorWindow::updateBenchmarkReplay`, `QtSimulatorWindow::benchmarkFramePresented`, `QtSimulatorWindow::cancelPerformanceBenchmark`, `QtSimulatorWindow::finishBenchmarkCase`, `QtSimulatorWindow::finishPerformanceBenchmark`, `QtSimulatorWindow::benchmarkProgress`|

## Recording and export

Body samples → recorder → replay window or movie. NativeRecordingRoundTrip and runtime seeking.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`FlightRecorder.h`, `FlightRecorder.cpp`|`FlightRecorder`, `RecordedMouseJoystick`|`seekForVideo`, `FlightRecorder::seekForVideo`, `FlightRecorder::interpolateChannels`, `FlightRecorder::hookEuler`, `FlightRecorder::hookWorldPosition`, `FlightRecorder::worldPositionAt`, `FlightRecorder::hookMouseJoystick`, `FlightRecorder::interpolateDouble`|
|`DataRecorder.h`, `DataRecorder.cpp`|`DataRecorder`, `IDataRecordable`, `FileInfo`, `DataValue`, `Record`|`setRecorderHook`, `hasRecording`, `recordInitialSample`, `record`, `seek`, `load`, `sampleDoubleVector`, `apply`|
|`PlaybackPanel.h`, `PlaybackPanel.cpp`|`PlaybackPanel`, `QPainter`, `Control`, `Button`|`controlAt`, `paint`, `graduationStep`, `PlaybackPanel::controlAt`, `PlaybackPanel::paint`, `contains`, `fractionAt`, `speedMenuAnchor`|
|`ReplayLibrary.h`, `ReplayLibrary.cpp`|`ReplayLibrary`, `JSONRigidBody`, `Entry`|`ReplayLibrary::aircraftCode`, `ReplayLibrary::unusedStem`, `ReplayLibrary::checkDirectory`, `ReplayLibrary::inspect`, `ReplayLibrary::save`, `save`, `occupied`|
|`QtSimulatorVideo.cpp`|`CaptureContext`, `CaptureGlState`|`QtSimulatorWindow::GetScreenDims`, `QtSimulatorWindow::renderSeconds`, `QtSimulatorWindow::renderStepSeconds`, `QtSimulatorWindow::showVideoExport`, `QtSimulatorWindow::beginVideoCapture`, `QtSimulatorWindow::captureVideoFrame`, `QtSimulatorWindow::endVideoCapture`, `isCurrent`|
|`ReplayVideoExportDialog.h`, `ReplayVideoExportDialog.cpp`|`ReplayVideoExportDialog`, `QCheckBox`, `QComboBox`, `QDoubleSpinBox`, `QLabel`|`stopCapture`, `ReplayVideoExportDialog::suggestPath`, `ReplayVideoExportDialog::startExport`, `ReplayVideoExportDialog::pump`, `ReplayVideoExportDialog::showProgress`, `ReplayVideoExportDialog::readEncoderErrors`, `ReplayVideoExportDialog::encoderFinished`, `ReplayVideoExportDialog::stopCapture`|

## Diagnostics and calibration

F11 → isolated evaluation or live observer. Check VirtualWindTunnel and runtime flow.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`AerodynamicDiagnosticsWindow.h`, `AerodynamicDiagnosticsWindow.cpp`|`AerodynamicDiagnosticsWindow`, `BAAirbus320JSONRigidBody`, `JSONRigidBody`, `MouseResponsePlot`, `QComboBox`|`showWindTunnel`, `toggleRecording`, `stopRecording`, `isRecording`, `isNativeRecording`, `showRecordingLibrary`, `playLastReplay`, `updatePolling`|
|`AeroFlow.h`, `AeroFlow.cpp`|`AeroFlow`, `Aircraft`, `Mode`, `Quality`, `Colour`|`updateRate`, `finite`|
|`AeroFlowDisplay.h`, `AeroFlowDisplay.cpp`|`OpenGLPipeline`, `Renderer`, `AeroFlow`, `Display`, `Impl`|`previewLoading`, `renderLines`, `main`, `Display::previewLoading`, `reset`, `release`, `draw`, `preview`|
|`AeroFlowPanel.h`, `AeroFlowPanel.cpp`|`AeroFlowPanel`, `QtSimulatorWindow`, `QComboBox`, `QDoubleSpinBox`, `QLabel`|`evaluate`, `applyCondition`, `stepSweep`, `paintEvent`, `AeroFlowPanel::applyCondition`, `AeroFlowPanel::evaluate`, `AeroFlowPanel::stepSweep`, `activate`|
|`VirtualWindTunnel.h`, `VirtualWindTunnel.inl`|`JSONRigidBody`, `AeroFlow`, `TunnelResult`, `Tunnel`, `State`|`Tunnel::evaluate`, `configure`, `supported`, `Tunnel::diagnosticTrajectory`|
|`VirtualWindTunnelTests.h`, `VirtualWindTunnelTests.cpp`|—|`runVirtualWindTunnelTests`|
|`FlightCalibration.h`, `FlightCalibration.cpp`|`FlightCalibration`, `GPSLocation`, `JSONRigidBody`, `WorldSystem`, `Aircraft`|`apply`, `runAirbusFlightControlBatch`, `testHarrierLateralEquilibrium`, `testHarrierPropulsion`, `testHarrierReactionControl`, `testHarrierAssistance`, `testHarrierTransition`, `testHarrierStage8BHandover`|
|`LongitudinalTrim.h`, `LongitudinalTrim.cpp`|`TrimSearchBounds`|`squared`, `converged`, `std::abs`|
|`A320TrimSolver.h`, `A320TrimSolver.cpp`|`A320TrimSolver`, `A320TrimCase`, `A320TrimCondition`, `A320TrimPoint`, `A320TrimDerivative`|`setTestElevator`, `advanceTestStep`, `controlGeometryReady`, `a320EstimatedStallIas`, `finite`, `planformArea`, `ready`, `clearLimiterDiagnostics`|
|`A320DynamicValidation.h`, `A320DynamicValidation.cpp`|`FlightRecorder`, `JSONRigidBody`, `A320DynamicCase`, `A320Disturbance`, `A320DynamicResult`|`advanceIsolatedFlightStep`, `writeSample`, `writeWrench`, `writeHeader`|

## Test harnesses

QtMain or calibration driver → fixtures → numerical outputs. See test inventory for entry points.

|Paths|Types and namespaces|Method and function anchors|
|---|---|---|
|`AirbusFCURenderer.inl`|—|`QtSimulatorWindow::fcuHit`, `QtSimulatorWindow::renderFcu`|
|`AirbusTrimPhaseCalibration.inl`|`PhaseExercise`, `DiagnosticPilot`, `PhaseScenario`, `SpringProbe`, `Scope`|`phaseRun`, `FlightCalibration::runAirbusTrimPhases`|
|`AirbusFlightControlCalibration.inl`|`FBWExercise`, `FBWTest`|`flyFBWTest`, `flightControlParameters`, `measureFlightControlCost`, `FlightCalibration::runAirbusFlightControlBatch`, `fixedFBWAuthority`, `runFBWRefinement`, `FlightCalibration::runAirbusAlphaSweep`, `FlightCalibration::runAirbusAutomaticPitchTrim`|
|`AtmosphereCalibration.inl`|`HarrierWindProbe`, `WindCase`, `DisturbanceCase`|`windRequire`, `testAtmosphereField`, `windPerformance`, `writeWindFixed`, `runWindFlight`, `readAerodynamicState`, `FlightCalibration::runAtmosphereValidation`|
|`GroundPhysicsCalibration.inl`|`GroundCase`|`groundMathChecks`, `groundProbe`, `a380HeavyParkingCheck`, `FlightCalibration::runGroundCalibration`|
|`MassPropertiesCalibration.inl`|`mp`, `LoadPoint`, `RestoreMassProperties`|`massMathTests`, `exportLoading`, `forceReferenceAudit`, `staticMassWheelProbe`, `loadingDerivatives`, `loadingFlightAudit`, `checked`, `matrixFields`|
|`SR22Calibration.inl`|—|`sr22FixedTests`, `sr22ReplayCheck`, `propFields`, `sr22PropellerGrid`, `sr22Cost`, `sr22GeometryAndStability`, `sr22TimeHistories`, `FlightCalibration::runSR22Calibration`|
|`SR22Stage2Calibration.inl`|—|`QObject::tr`, `sr22Stage2Audits`|
|`tests/RuntimeForceMeasurement.inl`|—|—|
|`tests/StructuralContactTest.inl`|—|`testStructuralContact`|
|`tests/ForceMeasurementTest.inl`|—|`testForceMeasurement`|
|`tests/ForceMeasurementTrace.inl`|`ForceMeasurementTrace`|`before`, `header`, `append`|
|`tests/CircularTest.inl`|—|`testCircular`|
|`tests/TyreTest.inl`|—|`testTyre`|
|`tests/WheelBalance.cpp`|—|`main`|
|`tests/RuntimeCircle.inl`|—|—|
|`tests/WheelLedger.h`|`WheelLedger`, `Account`|`sample`, `open`, `end`|
|`tests/RuntimeFlowSmoke.h`|—|`runRuntimeFlowSmoke`|
|`tests/RuntimeLifecycleSmoke.h`|—|`runRuntimeLifecycleSmoke`, `runRuntimeApproachSmoke`|
|`tests/RuntimeFCU.inl`|—|—|
|`tests/RuntimeAutopilot.inl`|—|—|
|`tests/AirbusRecoverySweep.inl`|—|`longitudinalSweep`|
|`tests/AirbusAutothrustCalibration.inl`|—|`FlightCalibration::testAutothrust`, `FlightCalibration::runAutothrust`|
|`tests/AirbusAutopilotCalibration.inl`|—|`FlightCalibration::testAutopilotStage1`, `FlightCalibration::runAutopilotStage1`|
|`tests/AirbusGuidanceCalibration.inl`|—|`FlightCalibration::testGuidance`, `FlightCalibration::runGuidance`|
|`tests/AirbusFCUTests.inl`|—|`checkFcu`, `runFcuPairs`|

## Stage 4F-A • 2026-12-31

[CoupledImpact.h](../CoupledImpact.h) owns the fixed-size projected solver and [tests/CoupledImpactTest.inl](../tests/CoupledImpactTest.inl) its analytical and timing fixtures. QtMain.cpp dispatches diagnostic options. StructuralContact.h and SpringForceGenerator.cpp gate and gather transmitted stops. RigidBody.cpp and JSONRigidBody.cpp handle integration and branch timing. StepImpulseAudit.h carries observations. Follow tests/ForceMeasurementTrace.inl, tests/AirbusAutothrustCalibration.inl and AirbusTrimPhaseCalibration.inl for exports. AerodynamicDiagnosticsWindow.cpp presents live observations. tests/RuntimeCircle.inl supplies the scripted geometry, frame and old-recording controls.

## Stage 4F-D wheel results

[WheelDynamics.h](../WheelDynamics.h) contains the axle and tyre impulse operators. AudiA8RigidBody.cpp routes scripted acceleration only inside scope. SpringModel.cpp keeps normal support, SpringForceGenerator.cpp gathers the patch, JSONRigidBody.cpp submits the wrench once, and [WheelDynamicsLedger.h](../tests/WheelDynamicsLedger.h) exports per-wheel data. [RuntimeCircle.inl](../tests/RuntimeCircle.inl) owns fixture selection. [WheelDynamicsTest.inl](../tests/WheelDynamicsTest.inl) provides CTest checks. See [test inventory](calibration/TEST_INVENTORY.md).

## 4F-E additions

StaticSupport.h owns the opt-in per-leaf constrained impulses. SpringModel.cpp and WheelSpringForceGenerator.cpp collect the aircraft patch. SpringForceGenerator.cpp collects the Audi patch. JSONRigidBody.cpp applies the common tangential response before integration. tests/StaticSupportTest.inl and QtMain.cpp register numerical checks. tests/RuntimeCircle.inl owns scripted placement, telemetry and isolated candidate selection. AerodynamicDiagnosticsWindow.cpp displays estimated states and gravity support demand for the live selected wheel.

## 4F-L • proving ground paths

StuntRoad.h owns strip geometry, block queries and live state. StuntLab.cpp owns the render mesh, QtSimulatorWindow placement, camera choices, leaf observer and analytic CTest. SpringForceGenerator.cpp includes StuntContact.inl. AudiA8RigidBody.cpp tracks rim work. JSONRigidBody.cpp observes the selected Audi. AerodynamicDiagnosticsWindow.cpp includes ProvingPanel.inl. tests/RuntimeFlowSmoke.h dispatches tests/RuntimeStunt.inl. RingRoad.h retains the original generator.

## Engineering storage

[Resolver](../tools/calibration_root.py) owns identity, categories and capacity. [Storage CLI](../tools/storage.py) owns job lifecycles and transfers. [Integrity helpers](../tools/storage_files.py) handle receipts, archives and reference selection. [Scheduler control](../tools/CalibrationAutoSync.ps1) retains the disabled registration. Foreground preflight in storage.py handles transfers. [Fault tests](../tests/test_calibration_storage.py) isolate fake volumes. Pass fresh absolute job paths to existing fixture entry points, including tests/RuntimeStunt.inl.

## 4F-D2 opt-in research

[BrakeStudy.h](../BrakeStudy.h) supplies spin and allocation for JSONRigidBody and StuntContact. [BrakePanel.inl](../BrakePanel.inl) hosts isolated F11 studies. [RuntimeCircle](../tests/RuntimeCircle.inl) consumes plans and [RuntimeStunt](../tests/RuntimeStunt.inl) accepts extended proving rows. [BrakeReport](../tests/BrakeReport.py) analyses logs.

## Joint laboratory

IntegratedContact.h owns frozen constraints and scoped activation. JSONRigidBody.cpp collects eligible strike batches. SpringForceGenerator.cpp and WheelSpringForceGenerator.cpp supply rows. StuntContact.inl and StuntRoad.h handle optional proving modes. BrakePanel.inl displays them. tests/IntegratedContactTest.inl, tests/RuntimeStunt.inl and tests/RuntimeCircle.inl cover the rig, road and capture. See [architecture](physics/CONTACT_ARCHITECTURE.md).

## 4F-G • opt-in brake study

AntiLock.h owns acquisition, estimator, filtered load allocation, pressure and counters. BrakeStudy.h dispatches, BrakePanel.inl hosts F11, tests/RuntimeCircle.inl owns configuration and pressure CSV, tests/ABSFixture.inl provides CLI fixtures registered through QtMain.cpp and CMake. tests/ABSReport.py and tests/ABSExplorer.py process existing observations offline.

## 4F-H source map

RigidBody.cpp retains R0 and dispatches opt-in RotationStudy.h. RotationLab.h drives real body updates, RotationPanel.h supplies the isolated F11 display. QtMain.cpp owns CLI selection. tests/RotationFixture.inl and tests/RotationMath.inl exercise C++ and GLM. tests/RotationPlans.py, RotationReference.py and RotationReport.py generate inputs, independent solutions and comparisons. AirbusTrimPhaseCalibration.inl observes captured leaf impulses. tests/RuntimeCircle.inl exercises the panel.

## H2 backend entry points

PhysicsMath.h contains the GLM adapters, validation and solves. PhysicsKernel.h contains R0–R7 double kernels, process/backend selection and instrumentation. RigidBody.cpp, JSONRigidBody.cpp and StructuralContact.h dispatch the physical calculations. ForceGenerator.cpp observes clipping. RotationPanel.h uses thread-scoped selection. QtMain.cpp exposes the diagnostic switches. tests/MathPolicy.inl and tests/MathPlans.py cover numerical probes and schedules.


## Stage 4F-I update

SuspensionClock.h defines tick accounting and scoped counters. tests/SuspensionRuntime.inl runs native cases, tests/IntegratedContactTest.inl exercises IntegratedContact.h brake pairing, tests/SuspensionReport.py reconstructs energy. AerodynamicDiagnosticsWindow.cpp owns the isolated F11 comparison.

## Stage 4F-J review

[ImpactExperiment.h](../ImpactExperiment.h) and QtMain.cpp select calibration-only branches. SpringForceGenerator predicts stop crossings. JSONRigidBody captures the free manifold and IntegratedContact solves joint rows. RigidBody separates the L3 kick. [ContactPlatform.h](../ContactPlatform.h) and [tests](../tests/ContactPlatformTest.inl) isolate moving supports and dynamic pairs. [Reduction](../tests/StructuralReport.py) reads closed evidence. RuntimeCircle and RuntimeStunt own the fitted placement and hard-road diagnostics.

### K3 Audi presentation addendum

AudiPresentation.h, QtSimulatorWindow.cpp and WheelSpringForceGenerator.cpp own the focused live wheel pose pair and presentation scope. SpringModel, export and replay retain original angle values.
