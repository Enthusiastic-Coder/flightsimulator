#pragma once

#include "GravityForceGenerator.h"
#include "ObjMeshRigidBody.h"
#include "WheelSpringForceGenerator.h"
#include <array>

class QPointF;

class AudiA8RigidBody final : public ObjMeshRigidBody
{
public:
    AudiA8RigidBody();
    void initialiseGeometry() override;
    void reset() override;
    void updateCameraView() override;
    static constexpr double driverHorizontalFovDegrees = 92.0;
    void applyBrakes(bool enabled) override;
    bool brakesSelected() const { return _brakesSelected; }
    void clearDriveInput();
    static bool mouseNeutralRegion(const QPointF& displacement);

    enum class BrakeInput { Off, Progressive, Full };
    struct DriverState
    {
        double groundSpeedMps;
        double forwardSpeedMps;
        double steeringDegrees;
        double accelerator;
        BrakeInput brake;
    };
    DriverState driverState();

private:
    class DriveControls final : public GSForceGenerator
    {
    public:
        FORCEGENERATOR_TYPE(Type_Custom)

        explicit DriveControls(AudiA8RigidBody& body) : _body(body) {}
        void onApplyForce(Particle* particle, double dt) override;

    private:
        AudiA8RigidBody& _body;
    };

    void setUpForceGenerators();
    void setUpVisualPivots();
    std::array<SpringModel*, 4> driveWheels();

    bool _brakesSelected = false;
    bool _mouseDriveArmed = false;
    double _accelerator = 0.0;
    BrakeInput _brakeInput = BrakeInput::Off;

    DriveControls _custom_fg{*this};
    GravityForceGenerator _gravityFG;

    WheelSpringForceGenerator _leftFrontWheel, _rightFrontWheel, _leftRearWheel, _rightRearWheel;
    SpringForceGenerator _frontLeft, _frontRight, _frontLeftCeiling, _frontRightCeiling;
    SpringForceGenerator _rearLeftCeiling, _rearRightCeiling, _rearLeft, _rearRight;
};
