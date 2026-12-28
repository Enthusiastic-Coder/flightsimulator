#pragma once

#include "A380AileronSchedule.h"



#include "WindTunnelForceGenerator.h"
#include "SpringForceGenerator.h"
#include "GravityForceGenerator.h"
#include "ConstrainedSpringForceGenerator.h"
#include "AeroForceGenerator.h"
#include "AeroWheelSpringForceGenerator.h"
#include "AircraftEngineForceGenerator.h"
#include "AircraftLandingGear.h"
#include "AircraftHighLift.h"
#include "A380CleanAerodynamics.h"
#include "TrackerAirbusRigidBody.h"
#include <array>

class BAAirbus380CustomForceGenerator : public GSForceGenerator
{
public:
	FORCEGENERATOR_TYPE( Type_Custom )

	BAAirbus380CustomForceGenerator();
	void onApplyForce(Particle *p, double dt) override;
    double parasiteCd = A380CleanAerodynamics::residualParasiteCd;
};

/////////////////////////////////////////////////////////

class A380HighLiftWing final : public AeroForceGenerator
{
public:
    using AeroForceGenerator::AeroForceGenerator;
    void onApplyForce(Particle* particle, double dt) override;
    void setRecorderHook(FlightRecorder& recorder) override;
    const Vector3D& additionalWake() const { return _additionalWake; }
    const Vector3D& cleanWake() const { return _cleanWake; }
    void enableCleanWake(bool enabled) { _cleanWakeEnabled = enabled; }
    void useLegacyRightWingRecorder() { _legacyRightWingRecorder = true; }

private:
    Vector3D _additionalWake;
    Vector3D _cleanWake;
    bool _cleanWakeEnabled = true;
    bool _legacyRightWingRecorder = false;
};

class BAAirbus380JSONRigidBody : public TrackerAirbusRigidBody, public WheelConstrainedSpring<0,BAAirbus380JSONRigidBody>
{
public:
	explicit BAAirbus380JSONRigidBody(std::string name, const std::string& calibrationGeometry = {});
    bool toggleLandingGear() override;
    LandingGearState landingGearState() override;
    void setRecorderHook(FlightRecorder& recorder) override;
    AircraftExteriorPose exteriorPose() override;
    void update(double dt) override;
    void reset() override;
    void airFlapIncr(int increment) override;
    const HighLiftPosition& highLiftState() const { return _highLift; }
    static double targetFlap(int configuration);
    static double targetSlat(int configuration);
    TurbofanDynamics::State engineState(int index, bool playback) const;
    A380Ailerons::Limits aileronScheduleLimits() const;
    bool aileronScheduleActive() const;

	BAAirbus380CustomForceGenerator _custom_fg;

	AeroWheelSpringForceGenerator	_front_wheel,
		_left_front_wheel,
		_left_back_wheel,
		_right_front_wheel,
		_right_back_wheel;

	SpringForceGenerator _under_engine_pod[4];

	SpringForceGenerator _front_nose, _rear_body;

	SpringForceGenerator _above_nose, _above_vtail;

	SpringForceGenerator _lower_rear_body;
	SpringForceGenerator _left_wing_horiz, _right_wing_horiz;
	SpringForceGenerator _left_tail_horiz, _right_tail_horiz;

    using Engine = AircraftEngineForceGenerator;
    Engine _engine[4]{Engine{Engine::ThrustResponse::A380Trent970}, Engine{Engine::ThrustResponse::A380Trent970},
                      Engine{Engine::ThrustResponse::A380Trent970}, Engine{Engine::ThrustResponse::A380Trent970}};

	AeroForceGenerator _vertical_tail;
    // Keep wings before tails in object layout. The 15 Hz force
    // group orders equal-rate generators by address, so their wake is ready.
	A380HighLiftWing _left_wing;
	A380HighLiftWing _right_wing;
	AeroForceGenerator _left_tail_wing;
	AeroForceGenerator _right_tail_wing;

	GravityForceGenerator _gravityFG;
	AoaClData _wingAoaData;
	AoaClData _rudderAoaData;
	AoaClData _elevatorAoaData;

	//	PFDView _pfdInstrument;

    bool onMouseWheel(int wheelDelta) override;
    bool onAsyncKeyPress(IScreenMouseInfo* scrn, float dt) override;
    void applyBrakes(bool enabled) override;
    void clearMouseFlightCommands() override;
    void updateCameraView() override;
    void readRollPitchCommands(float& roll, float& pitch) override;
    std::optional<FlightControlDeflections> flightControlDeflections() override;

    float getPower(int engine) override;
	float getPowerOutput(int engine) override;
    void setPower(float value) override;
 
private:
    bool _parkingBrake = false;
    friend struct FlightCalibrationAccess;
    AircraftLandingGear _landingGear{&_front_wheel, &_left_front_wheel, &_right_front_wheel,
                                    &_left_back_wheel, &_right_back_wheel};
    HighLiftPosition _highLift;
    void hookAdditionalReplayChannels(FlightRecorder& recorder) override;
    void orderForceGroup(std::vector<GSForceGenerator*>& group) override;
    void configureHighLiftAerodynamics();
    void configureCleanAerodynamics(A380CleanAerodynamics::Stage stage);
    void configureAirframeEffects(A380CleanAerodynamics::AirframeEffects effects);
    std::array<AeroWheelSpringForceGenerator*,5> gearAssemblies();
    void configureGearDrag(double coefficient);
    A380HighLiftAerodynamics::Increments calibratedDeviceIncrements(double aoa, double mach,
        const AeroSectionSubElementForceGenerator& panel, double cleanCl);
    void advanceHighLiftActuators(double dt);
    A380CleanAerodynamics::AirframeEffects _airframeEffects = A380CleanAerodynamics::productionEffects;
    std::array<double,2> _tailWakeEffectiveness{};
    AoaClData _tabulatedWingPolar;
    AoaClData _tabulatedFinPolar;
    bool _tabulatedWingLoaded = false;
    bool _tabulatedFinLoaded = false;
    bool mainGearOnGround() override;
    FlightControlSurfaces controlledSurfaces() override;
    void prepareRollAllocation(const FlightControlSurfaces&,AirbusFBW::State&) override;
    void setControlledAilerons(const FlightControlSurfaces&,float target) override;
    A380Ailerons::Limits _aileronLimits;
    bool _aileronAllocationActive=false;
    FlightControlConfiguration controlConfiguration() override;
    AirbusSpoilers::MainContact spoilerMainContact() override;
    double highLiftAirspeed();
	void addForceGenerators(const std::string& calibrationGeometry);

};

