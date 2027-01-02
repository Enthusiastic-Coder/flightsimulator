#pragma once

#include <array>
#include "Airport.h"
#include "AeroForceGenerator.h"
#include "GravityForceGenerator.h"
#include "JSONRigidBody.h"
#include "SR22Reference.h"
#include "SR22Propeller.h"
#include "TrackerAircraftExterior.h"
#include "WheelSpringForceGenerator.h"

class SR22RigidBody : public JSONRigidBody
{
public:
    explicit SR22RigidBody(Airport airport);
    TrackerAircraftExterior& exterior() { return _exterior; }
    AircraftExteriorPose exteriorPose();
    float rpm() const { return _propeller.rpm; }
    std::optional<double> thrustNewtons(bool playback) const
    {
        if (playback && !_propeller.engineSample)
            return std::nullopt;
        return _propeller.thrustNewtons;
    }
    double flapDegrees() const { return _flapDegrees; }
    int flapDetent(bool playback) const;
    float manualTrim() const { return _manualTrim; }
    float manualTrimCommand() const { return _trimCommand; }
    float pilotPitchCommand() const { return _pilotPitch; }
    const SR22Propeller::Loads& propellerLoads() const { return _propeller.loads; }
    double bladePitch() const { return _propeller.state.pitch; }
    double fixedGearDrag() const;
    static float elevatorTarget(float pilot, float trim);
    static double elevatorPolarAngle(double localAoA, double spanwisePosition, double actualAngle);
    void setPitchCommands(float pilot,float trim,bool immediate);
    static constexpr float aileronTravel=12.5f, noseUpTravel=25, noseDownTravel=15;
    static constexpr float trimUp=17, trimDown=10.5f, trimRate=3;

    void initialiseGeometry() override;
    void releaseGraphics() override { _exterior.release(); }
    Matrix3x3F physicalInertia() const override;
    std::optional<BoundingBox> renderBounds() const override;
    void renderMesh(Renderer* renderer, unsigned int shadowMaps) override;
    void updateCameraView() override;
    void reset() override;
    void airFlapIncr(int increment) override;
    void update(double dt) override;
    float getPower(int) override { return _propeller.throttle; }
    float getPowerOutput(int) override;
    void setPower(float percent) override;
    bool onMouseWheel(int delta) override;
    bool onAsyncKeyPress(IScreenMouseInfo* screen, float dt) override;
    void clearMouseFlightCommands() override;
    void applyBrakes(bool enabled) override { _brakes = enabled; }
    void setRecorderHook(FlightRecorder& recorder) override;

private:
    friend struct FlightCalibrationAccess;
    enum class CalibrationStage { LegacyHinges=-1, Hinges, CleanWing, FlapsAndDrag, Propulsion, Wake, Final };
    class Propeller final : public GSForceGenerator
    {
    public:
        FORCEGENERATOR_TYPE(Type_Custom)
        void onApplyForce(Particle* particle, double dt) override;
        void advance(GSRigidBody& body, double dt);
        void settle(GSRigidBody& body);
        double axialAirflow(GSRigidBody& body);
        void publish();
        SR22Propeller::State state;
        SR22Propeller::Loads loads;
        SR22Propeller::EngineMode mode=SR22Propeller::EngineMode::Running;
        bool legacy=false, isolated=false;
        bool auditHousingTorque=true;
        bool precisionBalance=false;
        float throttle = 0.0f;
        float rpm = SR22Reference::idleRpm;
        double powerFraction = SR22Reference::idlePowerFraction;
        double thrustNewtons = 0;
        int engineSample = 0;
        double phase = 0.0; // Unwrapped so replay interpolation crosses revolutions continuously.
    };
    class AirframeDrag final : public GSForceGenerator
    {
    public:
        FORCEGENERATOR_TYPE(Type_Custom)
        void onApplyForce(Particle*,double) override;
        double effectiveArea=0, dragN=0;
    };
    class Wing final : public AeroForceGenerator
    {
    public:
        using AeroForceGenerator::AeroForceGenerator;
        void onApplyForce(Particle* particle,double dt) override;
        Vector3D tailWake;
        bool estimateWake=true;
    };

    AeroControlSurface* rollSurface(AeroForceGenerator& wing);
    AeroControlSurface* pitchSurface(AeroForceGenerator& tail);
    void configureCalibrationStage(CalibrationStage stage);
    bool _auditAxialWash = true;
    void orderForceGroup(std::vector<GSForceGenerator*>& group) override;
    ForceGroup aerodynamicGroup(const GSForceGenerator& generator) const override;
    void playbackStateChanged() override;
    void readRollPitchCommands(float& roll, float& pitch) override;
    std::optional<FlightControlDeflections> flightControlDeflections() override;
    void hookAdditionalReplayChannels(FlightRecorder& recorder) override;
    std::array<AoaClData, 3> _wingPolars;
    AoaClData _tailPolar;
    Wing _leftWing{&_wingPolars[0], true}, _rightWing{&_wingPolars[0], true};
    AeroForceGenerator _leftTail{&_tailPolar}, _rightTail{&_tailPolar}, _fin{&_tailPolar};
    GravityForceGenerator _gravity;
    Propeller _propeller;
    std::array<AirframeDrag,3> _gearDrag;
    AirframeDrag _parasite;
    std::array<WheelSpringForceGenerator, 3> _wheels;
    TrackerAircraftExterior _exterior{TrackerAircraftExterior::Type::SR22};
    int _flapDetent = 0;
    double _flapDegrees = 0.0;
    double _visualTime = 0.0;
    float _pilotPitch=0, _trimCommand=0, _manualTrim=0;
    CalibrationStage _stage=CalibrationStage::Final;
    bool _brakes = false;
};
