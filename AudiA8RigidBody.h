#pragma once

#include "GravityForceGenerator.h"
#include "ObjMeshRigidBody.h"
#include "WheelSpringForceGenerator.h"

class AudiA8RigidBody final : public ObjMeshRigidBody
{
public:
    AudiA8RigidBody();
    void initialiseGeometry() override;
    void airResetPos() override;
    void updateCameraView() override;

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
    void resetStartPosition();

    DriveControls _custom_fg{*this};
    GravityForceGenerator _gravityFG;

    WheelSpringForceGenerator _leftFrontWheel, _rightFrontWheel, _leftRearWheel, _rightRearWheel;
    SpringForceGenerator _frontLeft, _frontRight, _frontLeftCeiling, _frontRightCeiling;
    SpringForceGenerator _rearLeftCeiling, _rearRightCeiling, _rearLeft, _rearRight;
};
