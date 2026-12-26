#pragma once

#include <array>
#include "Airport.h"
#include "AeroForceGenerator.h"
#include "GravityForceGenerator.h"
#include "JSONRigidBody.h"
#include "SR22Reference.h"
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
    class Propeller final : public GSForceGenerator
    {
    public:
        FORCEGENERATOR_TYPE(Type_Custom)
        void onApplyForce(Particle* particle, double dt) override;
        void advance(GSRigidBody& body, double dt);
        float throttle = 0.0f;
        float rpm = SR22Reference::idleRpm;
        double powerFraction = SR22Reference::idlePowerFraction;
        double thrustNewtons = 0;
        int engineSample = 0;
        double phase = 0.0; // Unwrapped so replay interpolation crosses revolutions continuously.
    };

    AeroControlSurface* rollSurface(AeroForceGenerator& wing);
    AeroControlSurface* pitchSurface(AeroForceGenerator& tail);
    void readRollPitchCommands(float& roll, float& pitch) override;
    std::optional<FlightControlDeflections> flightControlDeflections() override;
    void hookAdditionalReplayChannels(FlightRecorder& recorder) override;
    std::array<AoaClData, 3> _wingPolars;
    AoaClData _tailPolar;
    AeroForceGenerator _leftWing{&_wingPolars[0], true}, _rightWing{&_wingPolars[0], true};
    AeroForceGenerator _leftTail{&_tailPolar}, _rightTail{&_tailPolar}, _fin{&_tailPolar};
    GravityForceGenerator _gravity;
    Propeller _propeller;
    std::array<WheelSpringForceGenerator, 3> _wheels;
    TrackerAircraftExterior _exterior{TrackerAircraftExterior::Type::SR22};
    int _flapDetent = 0;
    double _flapDegrees = 0.0;
    double _visualTime = 0.0;
    bool _brakes = false;
};
