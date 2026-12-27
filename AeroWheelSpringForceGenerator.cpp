#include "stdafx.h"
#include "AeroWheelSpringForceGenerator.h"
#include "GSRigidBody.h"
#include "AirProperties.h"
#include "AerodynamicDiagnostics.h"
#include <algorithm>

void AeroWheelSpringForceGenerator::onApplyForce(Particle *p, double dt)
{
    const bool calibratedDrag = _extendedDragArea >= 0.0;
    if (!_gearContactEnabled && (!calibratedDrag || _gearExtension <= _exposureStart))
        return;

	GSRigidBody* pBody = static_cast<GSRigidBody*>(p);
    if (_gearContactEnabled)
        WheelSpringForceGenerator::onApplyForce(p, dt);

	Vector3D cp = getContactPoint();
	Vector3D velocityTotalLocal = pBody->getTotalBodyVelocity(cp);
	velocityTotalLocal -= pBody->toLocalGroundFrame(getWeather()->getWindFromPosition(cp));

	double fVelocity = velocityTotalLocal.Magnitude();
	double fDensity = AirProperties::Density(pBody->Height());
	double fDrag = 0.05 * fDensity * fVelocity * fVelocity;
    if (calibratedDrag)
    {
        if (!(fVelocity > 0.0 && fDensity > 0.0 && _gearExtension > _exposureStart))
            return;
        // The physical actuator supplies a bounded extension. Approximate
        // exposure with a smooth ramp whose slope vanishes at both locks.
        const double x = std::clamp((_gearExtension-_exposureStart)*_inverseExposureTravel,0.0,1.0);
        const double exposure = x*x*(3.0-2.0*x);
        fDrag = 0.5 * fDensity * fVelocity * fVelocity * _extendedDragArea * exposure;
    }

	pBody->setBodyFrame();
    auto* capture = pBody->aerodynamicCapture();
    const auto before = capture ? AerodynamicCapture::worldWrench(*pBody) : DiagnosticWrench{};
	applyForce(p, fDrag * -velocityTotalLocal.Unit());
    if (capture)
        capture->addGearDrag(AerodynamicCapture::worldWrench(*pBody) - before, cp, _gearDragStation);
}

void AeroWheelSpringForceGenerator::setExtendedDragArea(double areaM2, int station, double start, double end)
{
    _extendedDragArea = areaM2;
    _gearDragStation = station;
    _exposureStart = start;
    _inverseExposureTravel = 1.0/(end-start);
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
