cmake_minimum_required(VERSION 3.21)

project(FlightSimulator LANGUAGES CXX)

if(NOT WIN32 OR NOT MSVC)
	message(FATAL_ERROR "FlightSimulator currently requires Windows and the MSVC toolchain.")
endif()

if(NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
	message(FATAL_ERROR "FlightSimulator dependencies are available only for x64.")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGL Network)
find_package(glm 1.0 CONFIG QUIET)
if(NOT TARGET glm::glm)
	include(FetchContent)
	if(POLICY CMP0135)
		cmake_policy(SET CMP0135 NEW)
	endif()
	set(GLM_BUILD_LIBRARY OFF)
	FetchContent_Declare(glm
		URL https://codeload.github.com/g-truc/glm/tar.gz/refs/tags/1.0.3
		DOWNLOAD_NAME glm-1.0.3.tar.gz
		URL_HASH SHA256=6775e47231a446fd086d660ecc18bcd076531cfedd912fbd66e576b118607001
	)
	FetchContent_MakeAvailable(glm)
endif()

set(FLIGHTSIM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")
set(FLIGHTSIM_OPENAL_DIR "${FLIGHTSIM_ROOT}/openal/libs/Win64")
set(FLIGHTSIM_ASSIMP_DIR "${FLIGHTSIM_ROOT}/assimp2")

set(FLIGHTSIM_SOURCES
	AirbusCockpitDisplays.cpp
	AeroControlSurface.cpp
	AeroControlSurfaceBoundary.cpp
	AeroForceGenerator.cpp
	AerodynamicDiagnostics.cpp
	AerodynamicDiagnosticsWindow.cpp
	AeroSectionElementForceGenerator.cpp
	AeroSectionForceGenerator.cpp
	AeroSectionSubElementForceGenerator.cpp
	AeroWheelSpringForceGenerator.cpp
	AircraftCarrierRigidBody.cpp
	AircraftEngineForceGenerator.cpp
	A320EngineModel.cpp
	A320FlightEnvelope.cpp
	A380FlightEnvelope.cpp
	FlightEnvelopeSpeeds.cpp
	A320CalibrationPanel.cpp
	A320TrimSolver.cpp
	A320DynamicValidation.cpp
	LongitudinalTrim.cpp
	FlightCalibration.cpp
	FlightCalibrationPanel.cpp
	AircraftEngineNozzleBleeder.cpp
	AircraftEngineNozzleFeeder.cpp
	AeroFlow.cpp
	AeroFlowDisplay.cpp
	AeroFlowPanel.cpp
	VirtualWindTunnelTests.cpp
	AircraftObjMesh.cpp
	AirProperties.cpp
	AoaClData.cpp
	BA320RigidBody.cpp
	SR22RigidBody.cpp
	TrackerAircraftExterior.cpp
	TrackerAirbusRigidBody.cpp
	BA380RigidBody.cpp
	Camera.cpp
	CameraView.cpp
	CameraViewProvider.cpp
	CircularRunwayRigidBody.cpp
	ConstrainedSpringForceGenerator.cpp
	ProceduralMeshModels.cpp
    StuntLab.cpp
	ObjMeshRigidBody.cpp
	AudiA8RigidBody.cpp
	DataRecorder.cpp
	FlightRecorder.cpp
	ForceGenerator.cpp
	GPSTerrainData.cpp
	GPSTileBoundary.cpp
	GravityForceGenerator.cpp
	GSForceGenerator.cpp
	GSRigidBody.cpp
	HarrierRigidBody.cpp
	HeathrowRadar.cpp
	HeightTerrainData.cpp
	Hydraulics.cpp
	JSONRigidBody.cpp
	JSONRigidBodyBuilder.cpp
	JSONRigidBodyCollection.cpp
	loadWAV.cpp
	LondonGroundTile.cpp
	MeshData.cpp
	MeshGroupObject.cpp
	MeshModel.cpp
	MeshObject.cpp
	MeshSurfaceObject.cpp
	MipMapTerrainMeshModel.cpp
	MipMapTerrainMeshModelCollection.cpp
	NavigationDisplayRenderer.cpp
	EngineDisplayRenderer.cpp
	EnvironmentalClock.cpp
	EnvironmentSky.cpp
	EnvironmentControls.cpp
	PlaybackPanel.cpp
	ReplayLibrary.cpp
	ReplayVideoExportDialog.cpp
	QtSimulatorVideo.cpp
	EnvironmentWeather.cpp
	EnvironmentClouds.cpp
	FlightEffects.cpp
	FramePerformance.cpp
	QtSimulatorBenchmark.cpp
	OpenGLFontMeshBuilder.cpp
	OpenGLFontRenderer.cpp
	OpenGLFontTexture.cpp
	OpenGLFrameBuffer.cpp
	OpenGLPainter.cpp
	OpenGLPipeline.cpp
	OpenGLRenderBuffer.cpp
	OpenGLRenderer.cpp
	OpenGLSliderControl.cpp
	OpenGLTextureRenderer2D.cpp
	PfdRenderer.cpp
	InstrumentOverlay.cpp
	PerlinNoise.cpp
	PivotObjects.cpp
	ReferenceFrame.cpp
	RigidBody.cpp
	RigidBodyMeshManager.cpp
	RunwayLights.cpp
	ScaledHeightTerrainData.cpp
	SceneryManager.cpp
	QtGameLoop.cpp
	Win32JoystickSystem.cpp
	QtSimulatorWindow.cpp
	QtMain.cpp
	SimpleSpringModel.cpp
	ShaderFiles.cpp
	SkyDome.cpp
	SpringForceGenerator.cpp
	SpringModel.cpp
	SRTM30HeightTerrainData.cpp
	SRTMFilename.cpp
	stdafx.cpp
	TerrainGroupObject.cpp
	TerrainMeshModel.cpp
	TextureLoader.cpp
	TextureManager.cpp
	ThrottleQuadrantRenderer.cpp
	SR22CockpitRenderer.cpp
	TileNode.cpp
	TriangleFanQuadNode.cpp
	TurnDirection.cpp
	Weather.cpp
	WheelSpringForceGenerator.cpp
	WindTunnelForceGenerator.cpp
	WorldSystem.cpp
)

set(FLIGHTSIM_REQUIRED_LIBRARIES
	"${FLIGHTSIM_OPENAL_DIR}/OpenAL32.lib"
	"${FLIGHTSIM_ASSIMP_DIR}/Debug/Assimp32.lib"
	"${FLIGHTSIM_ASSIMP_DIR}/Release/Assimp32.lib"
	"${FLIGHTSIM_ROOT}/openal/Win32/x64/OpenAL32.dll"
	"${FLIGHTSIM_ASSIMP_DIR}/Debug/Assimp32.dll"
	"${FLIGHTSIM_ASSIMP_DIR}/Release/Assimp32.dll"
)

foreach(library IN LISTS FLIGHTSIM_REQUIRED_LIBRARIES)
	if(NOT EXISTS "${library}")
		message(FATAL_ERROR
			"Required dependency file not found: ${library}\n"
			"Restore the dependency submodules and their prebuilt x64 libraries.")
	endif()
endforeach()

add_executable(FlightSimulator ${FLIGHTSIM_SOURCES})

find_package(Git QUIET)
set(FLIGHTSIM_BUILD_COMMIT unknown)
if(Git_FOUND)
	execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse HEAD
		WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
		OUTPUT_VARIABLE FLIGHTSIM_GIT_HEAD OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
	if(FLIGHTSIM_GIT_HEAD MATCHES "^[0-9a-f]+$")
		set(FLIGHTSIM_BUILD_COMMIT "${FLIGHTSIM_GIT_HEAD}")
		execute_process(COMMAND "${GIT_EXECUTABLE}" symbolic-ref -q HEAD
			WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
			OUTPUT_VARIABLE FLIGHTSIM_GIT_REF OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
		foreach(ref IN ITEMS HEAD packed-refs "${FLIGHTSIM_GIT_REF}")
			if(NOT ref STREQUAL "")
				execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse --path-format=absolute --git-path "${ref}"
					WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
					OUTPUT_VARIABLE git_path OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
				if(EXISTS "${git_path}")
					set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${git_path}")
				endif()
			endif()
		endforeach()
	endif()
endif()
set_property(SOURCE QtSimulatorBenchmark.cpp APPEND PROPERTY COMPILE_DEFINITIONS
	FLIGHTSIM_BUILD_COMMIT="${FLIGHTSIM_BUILD_COMMIT}" FLIGHTSIM_BUILD_CONFIG="$<CONFIG>")

target_compile_options(FlightSimulator PRIVATE
	"$<$<COMPILE_LANGUAGE:CXX>:/EHsc>"
)

target_include_directories(FlightSimulator PRIVATE
	"${FLIGHTSIM_ROOT}"
	"${FLIGHTSIM_ROOT}/openal/include"
	"${FLIGHTSIM_ROOT}/sdk/include"
	"${FLIGHTSIM_ROOT}/assimp2/include"
)

target_link_libraries(FlightSimulator PRIVATE
	Qt6::Widgets
	Qt6::OpenGL
	Qt6::Network
	glm::glm
	"${FLIGHTSIM_OPENAL_DIR}/OpenAL32.lib"
	"$<$<CONFIG:Debug>:${FLIGHTSIM_ASSIMP_DIR}/Debug/Assimp32.lib>"
	"$<$<NOT:$<CONFIG:Debug>>:${FLIGHTSIM_ASSIMP_DIR}/Release/Assimp32.lib>"
	opengl32
	User32
	winmm
)

set(FLIGHTSIM_RUNTIME_ASSETS
	images
	Models
	RigidBodies
	Scenery
	skyboxes
	Sounds
	Terrain
	Textures
	Fonts
)

foreach(asset_directory IN LISTS FLIGHTSIM_RUNTIME_ASSETS)
	if(EXISTS "${FLIGHTSIM_ROOT}/${asset_directory}")
		add_custom_command(TARGET FlightSimulator POST_BUILD
			COMMAND "${CMAKE_COMMAND}" -E copy_directory
				"${FLIGHTSIM_ROOT}/${asset_directory}"
				"$<TARGET_FILE_DIR:FlightSimulator>/${asset_directory}"
			VERBATIM
		)
	endif()
endforeach()

add_custom_command(TARGET FlightSimulator POST_BUILD
	COMMAND "${CMAKE_COMMAND}" -E copy_if_different
		"$<IF:$<CONFIG:Debug>,${FLIGHTSIM_ASSIMP_DIR}/Debug/Assimp32.dll,${FLIGHTSIM_ASSIMP_DIR}/Release/Assimp32.dll>"
		"$<TARGET_FILE_DIR:FlightSimulator>"
	COMMAND "${CMAKE_COMMAND}" -E copy_if_different
		"${FLIGHTSIM_ROOT}/openal/Win32/x64/OpenAL32.dll"
		"$<TARGET_FILE_DIR:FlightSimulator>"
	VERBATIM
)

add_custom_command(TARGET FlightSimulator POST_BUILD
	COMMAND Qt6::windeployqt --no-translations --no-compiler-runtime
		"$<TARGET_FILE:FlightSimulator>"
	VERBATIM
)

# Synchronise shaders on every build.
add_custom_target(FlightSimulatorShaders
    COMMAND "${CMAKE_COMMAND}" -E copy_directory
        "${FLIGHTSIM_ROOT}/shaders"
        "$<TARGET_FILE_DIR:FlightSimulator>/shaders"
    COMMENT "Synchronising simulator shaders"
    VERBATIM
)

add_dependencies(FlightSimulator FlightSimulatorShaders)

include(CTest)
if(BUILD_TESTING)
    add_executable(FlightSimulatorAirbusFlightControlTest tests/AirbusFlightControlTest.cpp
        FlightEnvelopeSpeeds.cpp A320FlightEnvelope.cpp A380FlightEnvelope.cpp)
    target_include_directories(FlightSimulatorAirbusFlightControlTest PRIVATE "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.SixAxisTrim COMMAND "$<TARGET_FILE:FlightSimulator>" --geometry-study sixaxis)
    add_test(NAME FlightSimulator.GeometryTrim COMMAND "$<TARGET_FILE:FlightSimulator>" --geometry-study selftest)
    add_test(NAME FlightSimulator.AirbusFCU COMMAND "$<TARGET_FILE:FlightSimulator>" --autothrust-fcu-check unused)
    add_test(NAME FlightSimulator.TyreStudy COMMAND "$<TARGET_FILE:FlightSimulator>" --tyre-test)
    add_test(NAME FlightSimulator.ProvingGround COMMAND "$<TARGET_FILE:FlightSimulator>" --stunt-test)
    add_test(NAME FlightSimulator.StaticSupport COMMAND "$<TARGET_FILE:FlightSimulator>" --static-support-test)
    add_test(NAME FlightSimulator.ProductionPhysics COMMAND "$<TARGET_FILE:FlightSimulator>" --production-test)
    foreach(profile RANGE 0 5)
        add_test(NAME FlightSimulator.ProfileK${profile} COMMAND "$<TARGET_FILE:FlightSimulator>" --physics=K${profile} --production-test)
    endforeach()
    add_test(NAME FlightSimulator.RotationM1 COMMAND "$<TARGET_FILE:FlightSimulator>" --math=M1 --rotation-test)
    add_test(NAME FlightSimulator.RotationM2 COMMAND "$<TARGET_FILE:FlightSimulator>" --math=M2 --rotation-test)
    add_test(NAME FlightSimulator.FixedSchedule COMMAND "$<TARGET_FILE:FlightSimulator>" --check-FixedSchedule)
    add_test(NAME FlightSimulator.Compliance COMMAND "$<TARGET_FILE:FlightSimulator>" --check-Compliance)
    add_test(NAME FlightSimulator.DiscreteWork COMMAND "$<TARGET_FILE:FlightSimulator>" --check-discrete)
    add_test(NAME FlightSimulator.ContactBlock COMMAND "$<TARGET_FILE:FlightSimulator>" --check-coupling)
    add_test(NAME FlightSimulator.LoadPath COMMAND "$<TARGET_FILE:FlightSimulator>" --check-LoadPath)
    add_test(NAME FlightSimulator.Presentation COMMAND "$<TARGET_FILE:FlightSimulator>" --check-Presentation)
    add_test(NAME FlightSimulator.SpringClosure COMMAND "$<TARGET_FILE:FlightSimulator>" --check-SpringClosure)
    add_test(NAME FlightSimulator.SuspensionClock COMMAND "$<TARGET_FILE:FlightSimulator>" --clock-test)
    add_test(NAME FlightSimulator.MechanicalTravel COMMAND "$<TARGET_FILE:FlightSimulator>" --travel-test)
    add_test(NAME FlightSimulator.PlatformImpulse COMMAND "$<TARGET_FILE:FlightSimulator>" --platform-test)
    add_test(NAME FlightSimulator.SuspensionBlock COMMAND "$<TARGET_FILE:FlightSimulator>" --spring-test)
    add_test(NAME FlightSimulator.MatrixPolicy COMMAND "$<TARGET_FILE:FlightSimulator>" --math-test)
    add_test(NAME FlightSimulator.RotationMath COMMAND "$<TARGET_FILE:FlightSimulator>" --rotation-math)
    add_test(NAME FlightSimulator.Rotation COMMAND "$<TARGET_FILE:FlightSimulator>" --rotation-test)
    add_test(NAME FlightSimulator.AntiLock COMMAND "$<TARGET_FILE:FlightSimulator>" --abs-test)
    add_test(NAME FlightSimulator.IntegratedContact COMMAND "$<TARGET_FILE:FlightSimulator>" --joint-test)
    add_test(NAME FlightSimulator.BrakeStudy COMMAND "$<TARGET_FILE:FlightSimulator>" --brake-study-test)
    add_test(NAME FlightSimulator.WheelDynamics COMMAND "$<TARGET_FILE:FlightSimulator>" --wheel-dynamics-test)
    add_executable(WheelBalanceTests tests/WheelBalance.cpp)
    set_target_properties(WheelBalanceTests PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)
    add_test(NAME FlightSimulator.WheelBalance COMMAND WheelBalanceTests)
    add_test(NAME FlightSimulator.CircularSurface COMMAND "$<TARGET_FILE:FlightSimulator>" --circular-test)
    add_test(NAME FlightSimulator.CoupledImpact COMMAND "$<TARGET_FILE:FlightSimulator>" --impact-test)
    add_test(NAME FlightSimulator.StructuralContact COMMAND "$<TARGET_FILE:FlightSimulator>" --structural-contact-test)
    add_test(NAME FlightSimulator.LeafSensor COMMAND "$<TARGET_FILE:FlightSimulator>" --leaf-sensor-test)
    add_test(NAME FlightSimulator.ForceMeasurement COMMAND "$<TARGET_FILE:FlightSimulator>" --force-measurement-test)
    add_test(NAME FlightSimulator.AirbusAutothrust COMMAND "$<TARGET_FILE:FlightSimulator>" --autothrust-test)
    set_tests_properties(FlightSimulator.AirbusAutothrust PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.AirbusGuidance COMMAND "$<TARGET_FILE:FlightSimulator>" --guidance-test)
    set_tests_properties(FlightSimulator.AirbusGuidance PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.AirbusAutopilot COMMAND "$<TARGET_FILE:FlightSimulator>" --autopilot-test)
    set_tests_properties(FlightSimulator.AirbusAutopilot PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.RecoveryCoordination COMMAND FlightSimulatorAirbusFlightControlTest --recovery)
    add_test(NAME FlightSimulator.AirbusFlightControl COMMAND FlightSimulatorAirbusFlightControlTest)
    add_test(NAME FlightSimulator.HarrierProfileDrag COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-profile-drag-test)
    set_tests_properties(FlightSimulator.HarrierProfileDrag PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.HarrierConventionalAerodynamics COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-conventional-test)
    set_tests_properties(FlightSimulator.HarrierConventionalAerodynamics PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.HarrierLateralEquilibrium COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-lateral-test)
    set_tests_properties(FlightSimulator.HarrierLateralEquilibrium PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.HarrierPropulsion COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-propulsion-test)
    set_tests_properties(FlightSimulator.HarrierPropulsion PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.HarrierReactionControl COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-reaction-test)
    set_tests_properties(FlightSimulator.HarrierReactionControl PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.HarrierAssistance COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-assistance-test)
    set_tests_properties(FlightSimulator.HarrierAssistance PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.HarrierHover COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-hover-test)
    set_tests_properties(FlightSimulator.HarrierHover PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.HarrierTransition COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-transition-test)
    set_tests_properties(FlightSimulator.HarrierTransition PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.HarrierTransitionHandover COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-stage8b-handover-test)
    set_tests_properties(FlightSimulator.HarrierTransitionHandover PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.HarrierGroundContact COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-stage9-ground-test)
    set_tests_properties(FlightSimulator.HarrierGroundContact PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.HarrierWingGroundEffect COMMAND "$<TARGET_FILE:FlightSimulator>" --harrier-stage9-effect-test)
    set_tests_properties(FlightSimulator.HarrierWingGroundEffect PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.VirtualWindTunnel COMMAND "$<TARGET_FILE:FlightSimulator>" --wind-tunnel-test)
    set_tests_properties(FlightSimulator.VirtualWindTunnel PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.AtmosphericWind COMMAND "$<TARGET_FILE:FlightSimulator>" --atmosphere-test)
    set_tests_properties(FlightSimulator.AtmosphericWind PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
    add_test(NAME FlightSimulator.GroundPhysics COMMAND "$<TARGET_FILE:FlightSimulator>" --ground-physics-test)
    set_tests_properties(FlightSimulator.GroundPhysics PROPERTIES WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
	add_test(NAME FlightSimulator.MassProperties
		COMMAND "$<TARGET_FILE:FlightSimulator>" --mass-properties-test)
	set_tests_properties(FlightSimulator.MassProperties PROPERTIES
		WORKING_DIRECTORY "${FLIGHTSIM_ROOT}")
	add_executable(FlightSimulatorNativeRecordingTest
		tests/NativeRecordingRoundTrip.cpp
		DataRecorder.cpp
		FlightRecorder.cpp
	)
	target_compile_options(FlightSimulatorNativeRecordingTest PRIVATE /EHsc)
	target_include_directories(FlightSimulatorNativeRecordingTest PRIVATE
		"${FLIGHTSIM_ROOT}"
		"${FLIGHTSIM_ROOT}/sdk/include"
	)
	target_link_libraries(FlightSimulatorNativeRecordingTest PRIVATE Qt6::Core Qt6::OpenGL glm::glm)
	add_test(NAME FlightSimulator.NativeRecordingRoundTrip
		COMMAND "${CMAKE_COMMAND}" -E env "PATH=$<TARGET_FILE_DIR:Qt6::Core>;$ENV{PATH}"
			"$<TARGET_FILE:FlightSimulatorNativeRecordingTest>"
	)
endif()
