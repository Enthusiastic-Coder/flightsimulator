#pragma once


#include "JSONRigidBodyBuilder.h"
#include "SpringForceGenerator.h"
#include "GravityForceGenerator.h"
#include "WindTunnelForceGenerator.h"
#include "ConstrainedSpringForceGenerator.h"
#include "AircraftEngineNozzleFeeder.h"
#include "AircraftEngineNozzleBleeder.h"
#include "AircraftObjMesh.h"
#include "TrackerAircraftExterior.h"

class HarrierCustomForceGenerator : public GSForceGenerator
{
public:
	FORCEGENERATOR_TYPE( Type_Custom )

	HarrierCustomForceGenerator();
	void onApplyForce(Particle *p, double dt) override;
};

/////////////////////////////////////////////////////////

class HarrierJSONRigidBody : public JSONRigidBody, public WheelConstrainedSpring<0,HarrierJSONRigidBody>
{
public:
	explicit HarrierJSONRigidBody(std::string name);

//////////////////////////// Common //////////////////////////////
	std::vector<std::unique_ptr<AircraftEngineForceGenerator>> _engines;
//////////////////////////////////////////////////////////////////

	HarrierCustomForceGenerator _custom_fg;

	AeroWheelSpringForceGenerator _front_wheel, _left_wheel, _middle_wheel, _right_wheel;

	SpringForceGenerator _left_wing_horiz, _right_wing_horiz;
	SpringForceGenerator _left_tail_horiz, _right_tail_horiz;

	SpringForceGenerator _lower_rear_body;
	SpringForceGenerator _above_nose, _above_vtail;
	SpringForceGenerator _front_nose, _rear_body;

	AeroForceGenerator _vertical_tail;
	AeroForceGenerator _left_wing;
	AeroForceGenerator _right_wing;
	AeroForceGenerator _left_tail_wing;
	AeroForceGenerator _right_tail_wing;

	GravityForceGenerator _gravityFG;
	AoaClData _wingAoaData;
	AoaClData _rudderAoaData;
	AoaClData _elevatorAoaData;
	AircraftEngineNozzleFeeder _engineFG;

	AircraftEngineNozzleBleeder _leftWingBleed, _rightWingBleed;
	AircraftEngineNozzleBleeder _frontPitchBleed;
	AircraftEngineNozzleBleeder _rearPitchBleed, _rearYawBleed;

	AircraftEngineNozzleBleeder _leftEngineFrontBleed, _rightEngineFrontBleed;
	AircraftEngineNozzleBleeder _leftEngineBackBleed, _rightEngineBackBleed;


	//	PFDView _pfdInstrument;
	
    bool onMouseWheel(int wheelDelta) override;
    bool onSyncKeyPress() override;
    bool onAsyncKeyPress(IScreenMouseInfo* scrn, float dt) override;
    void clearMouseFlightCommands() override;
    void updateCameraView() override;
    void airFlapIncr(int increment) override;
    void update(double dt) override;
    void reset() override;
    bool initialiseForwardApproach(const GPSLocation& position, double heading, double flightPathDeg);
    int flapDetent() const { return _flapDetent; }
    float flapDegrees() const;
    float nozzleDegrees(bool playback = false) const;
    static constexpr float minimumNozzleDegrees=0;
    static constexpr float maximumNozzleDegrees=100;
    float commandedNozzleDegrees() const { return -_leftEngineFrontBleed.commandedPitch(); }
    float nozzleRateLimit() const { return _leftEngineFrontBleed.pitchRateLimit(); }
    float actualNozzleRate() const { return -_leftEngineFrontBleed.actualPitchRate(); }
    void setReactionPilotInput(const Vector3F& pilot,bool enabled);
    Vector3D transitionSurfaces(bool actual);
    void commandTransitionSurfaces(const Vector3D& command);
    bool transitionLoadedWheels();
    HarrierHover::Ground hoverGroundState();
    void enableWingGroundEffect(bool enabled);
    bool wingGroundEffectEnabled() const { return _wingGroundEffectEnabled; }
    bool commandLiveNozzleDegrees(float degrees);
    TurbofanDynamics::State engineState(bool playback) const { return _engineFG.turbofanState(playback); }
    void readRollPitchCommands(float& roll, float& pitch) override;
    std::optional<FlightControlDeflections> flightControlDeflections() override;

	float getPower(int engine) override;
    void setPower(float value) override;
	float getPowerOutput(int engine) override;
    void onInitialise(WorldSystem*pWorldSystem) override;
    void releaseExterior();
    AircraftExteriorPose exteriorPose();
    TrackerAircraftExterior& exterior() { return _trackerExterior; }
    void releaseGraphics() override { releaseExterior(); }

protected:
	void setNozzleAngle(float fNozzleAngle);
    void initialiseMassGeometry();

 
private:
    bool _wingGroundEffectEnabled=false;
    bool _reactionJoystick=false;
    void initialiseGeometry() override;
    Matrix3x3F physicalInertia() const override;
    std::optional<BoundingBox> renderBounds() const override;
    void renderMesh(Renderer* renderer, unsigned int shadowMaps) override;
    void hookAdditionalReplayChannels(FlightRecorder& recorder) override;

    ForceGroup aerodynamicGroup(const GSForceGenerator&) const override;
    void releaseLegacyExterior();
    TrackerAircraftExterior _trackerExterior{TrackerAircraftExterior::Type::Harrier};
    AircraftObj::Textures _exteriorTextures;
    std::unique_ptr<AircraftObj::Model> _exterior;
    std::vector<GSForceGenerator::PivotObject*> _exteriorPivots;
    int _flapDetent = 0;
    float _recordedNozzlePitch = 0;

	void addForceGenerators();

};

