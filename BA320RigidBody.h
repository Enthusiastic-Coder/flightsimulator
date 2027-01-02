#pragma once

#include "AerodynamicDiagnostics.h"
#include <optional>

#include "AeroForceGenerator.h"
#include "AeroWheelSpringForceGenerator.h"
#include "AircraftEngineForceGenerator.h"
#include "SpringForceGenerator.h"
#include "GravityForceGenerator.h"
#include "ConstrainedSpringForceGenerator.h"
#include "AircraftLandingGear.h"
#include "TrackerAirbusRigidBody.h"

struct A320TrimCondition;
struct A320TrimPoint;

class BAAirbus320CustomForceGenerator : public GSForceGenerator
{
public:
	FORCEGENERATOR_TYPE( Type_Custom )

	BAAirbus320CustomForceGenerator();
	void onApplyForce(Particle *p, double dt) override;
};

/////////////////////////////////////////////////////////

// A320 main wing: cache its area-weighted, body-frame wake after the leaf pass.
class A320WakeWing final : public AeroForceGenerator
{
public:
    using AeroForceGenerator::AeroForceGenerator;
    void onApplyForce(Particle* particle, double dt) override;
    Vector3D wake() const { return _wake; }

private:
    Vector3D _wake;
};

enum class A320HighLiftConfig { Clean, One, OnePlusF, Two, Three, Full };

struct A320HighLiftState
{
    int lever = 0;
    int configuration = 0; // A320HighLiftConfig, recorded as a discrete channel.
    float flap = 0;
    float slat = 0;
    int available = 0;

    float targetFlap() const;
    float targetSlat() const;
    bool moving() const { return flap != targetFlap() || slat != targetSlat(); }
};

class BAAirbus320JSONRigidBody : public TrackerAirbusRigidBody, public WheelConstrainedSpring<0,BAAirbus320JSONRigidBody>
{
public:
	explicit BAAirbus320JSONRigidBody(std::string name);
    bool toggleLandingGear() override;
    LandingGearState landingGearState() override;
    void setRecorderHook(FlightRecorder& recorder) override;
    AircraftExteriorPose exteriorPose() override;
    A320HighLiftState highLiftState() const;
    void requestAerodynamicSnapshot() { _diagnosticRequested = true; }
    std::optional<AerodynamicSnapshot> consumeAerodynamicSnapshot();
    double diagnosticSimulationSeconds() const { return _diagnosticSimulationSeconds; }
    void clearManualPitchInput();
    void update(double dt) override;
    void reset() override;
    void selectAeroStudy(AeroStudy study) override;

    A320EngineState engineState(bool left, bool playback = false) const;
    bool initialiseTrimState(const A320TrimCondition& condition, const A320TrimPoint& point,
                             GPSLocation position, double headingDeg);

	BAAirbus320CustomForceGenerator _custom_fg;

	AeroWheelSpringForceGenerator _front_wheel, _left_wheel, _right_wheel;

	SpringForceGenerator _left_engine_under_pod, _right_engine_under_pod, _lower_rear_body;
	SpringForceGenerator _left_wing_horiz, _right_wing_horiz;
	SpringForceGenerator _left_tail_horiz, _right_tail_horiz;
	AircraftEngineForceGenerator _left_engine{AircraftEngineForceGenerator::ThrustResponse::A320Turbofan};
	AircraftEngineForceGenerator _right_engine{AircraftEngineForceGenerator::ThrustResponse::A320Turbofan};

	SpringForceGenerator _above_nose, _above_vtail;
	SpringForceGenerator _front_nose, _rear_body;

	AeroForceGenerator _vertical_tail;
	A320WakeWing _left_wing;
	A320WakeWing _right_wing;
	AeroForceGenerator _left_tail_wing;
	AeroForceGenerator _right_tail_wing;

	GravityForceGenerator _gravityFG;
	AoaClData _wingAoaData;
	AoaClData _rudderAoaData;
	AoaClData _elevatorAoaData;

	//	PFDView _pfdInstrument;
	
    bool onMouseWheel(int wheelDelta) override;
    bool onSyncKeyPress() override;
    bool onAsyncKeyPress(IScreenMouseInfo* scrn, float dt) override;
    void clearMouseFlightCommands() override;
    void updateCameraView() override;
    void readRollPitchCommands(float& roll, float& pitch) override;
    std::optional<FlightControlDeflections> flightControlDeflections() override;

    void airFlapIncr(int incr) override;
    float airGetAileron() const override;
    float airGetPitch() const override;
    void applyBrakes(bool bApply) override;

    float getPower(int engine) override;
	float getPowerOutput(int engine) override;
    TurbofanDynamics::State thrustEngine(int i) const override { return engineState(i==0); }
private:
    void applyPower(float value) override;
public:

    bool _parkingBrake = false;
 
private:
    friend class A320TrimAircraft;
    friend struct FlightCalibrationAccess;
    static double landingGearDragCoefficient();
    void configureLandingGearDrag(double deltaCd);
    AerodynamicCapture* takeAerodynamicCapture() override;
    ForceGroup aerodynamicGroup(const GSForceGenerator& generator) const override;
    void readAerodynamicState(AerodynamicCapture& capture, double dt) override;
    void publishAerodynamicCapture() override;
    AerodynamicCapture _diagnostics;
    bool _diagnosticRequested = false, _diagnosticReady = false;
    double _diagnosticSimulationSeconds = 0.0;
    void hookAdditionalReplayChannels(FlightRecorder& recorder) override;
    void orderForceGroup(std::vector<GSForceGenerator*>& group) override;
    void updateHighLift(double dt);
    void configureAerodynamics(bool exactSymmetricPolar);
    void updatePitchControls(double dt);
    double highLiftAirspeed();
    bool mainGearOnGround() override;
    FlightControlSurfaces controlledSurfaces() override;
    void setAutomaticStabiliser(const FlightControlSurfaces&,float left,float right) override;
    FlightControlConfiguration controlConfiguration() override;
    void setControlledElevator(const FlightControlSurfaces&,float target) override;
    AirbusSpoilers::MainContact spoilerMainContact() override;
    float _elevatorCommand = 0.0f;
    int _trimInput = 0;
    bool _trimReset = false;
    std::optional<float> _automaticTrimTarget;
    bool _pitchGeometryDirty = false;
    A320HighLiftState _highLift;
    AircraftLandingGear _landingGear{&_front_wheel, &_left_wheel, &_right_wheel};
	void addForceGenerators();

};

