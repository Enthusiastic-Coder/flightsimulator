#include "stdafx.h"
#include "AeroWheelSpringForceGenerator.h"
#include "GSRigidBody.h"
#include "AirProperties.h"
#include "AerodynamicDiagnostics.h"

void AeroWheelSpringForceGenerator::onApplyForce(Particle *p, double dt)
{
    if (!_gearContactEnabled)
        return;

	GSRigidBody* pBody = static_cast<GSRigidBody*>(p);
	WheelSpringForceGenerator::onApplyForce(p, dt);

	Vector3D cp = getContactPoint();
	Vector3D velocityTotalLocal = pBody->getTotalBodyVelocity(cp);
	velocityTotalLocal -= pBody->toLocalGroundFrame(getWeather()->getWindFromPosition(cp));

	Vector3D dragUnit = -velocityTotalLocal.Unit();

	double fVelocity = velocityTotalLocal.Magnitude();
	double fDensity = AirProperties::Density(pBody->Height());
	double fDrag = 0.05 * fDensity * fVelocity * fVelocity;

	pBody->setBodyFrame();
    auto* capture = pBody->aerodynamicCapture();
    const auto before = capture ? AerodynamicCapture::worldWrench(*pBody) : DiagnosticWrench{};
	applyForce(p, fDrag * dragUnit);
    if (capture)
        capture->addGearDrag(AerodynamicCapture::worldWrench(*pBody) - before, cp);
}

void AeroWheelSpringForceGenerator::setGearContactEnabled(bool enabled)
{
    if (enabled != _gearContactEnabled)
    {
        const auto drivingState = spring().getDrivingState();
        spring().reset();
        spring().setDrivingState(drivingState);
        _gearContactEnabled = enabled;
    }
}
