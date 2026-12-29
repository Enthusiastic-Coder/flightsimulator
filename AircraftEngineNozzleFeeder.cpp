#include "stdafx.h"
#include "AircraftEngineNozzleBleeder.h"
#include "AircraftEngineNozzleFeeder.h"
#include "GSRigidBody.h"
#include <algorithm>
#include <cmath>

AircraftEngineNozzleFeeder::AircraftEngineNozzleFeeder() :
    AircraftEngineForceGenerator(ThrustResponse::HarrierPegasus408),
	_fThrustLeft(0.0f),
	_bBleedOn(false),
	_fEnergy(0.0f)
{
}

void AircraftEngineNozzleFeeder::onApplyForce(Particle *p, double dt)
{
    auto& body = *static_cast<GSRigidBody*>(p);
    // Each solver evaluation has a fresh budget. The rotating nozzles decide
    // where this thrust acts, while reaction controls consume a share.
    _fThrustLeft = static_cast<float>(advanceTurbofan(body, dt));
    // Resolve actuator motion once before any bleed consumes thrust. The
    // first proportional nozzle follows the shared main-nozzle command.
    const AircraftEngineNozzleBleeder* mainNozzle=nullptr;
    for (auto* nozzle:_nozzles)
    {
        nozzle->updateNozzleAngle(float(dt));
        if (!mainNozzle && nozzle->_bThrustPercentage)
            mainNozzle=nozzle;
    }
    _fEnergy=mainNozzle
        ? float(std::sin(std::clamp(-mainNozzle->pitch(),0.0f,90.0f)/180.0f*M_PI))
        : 0.0f;
	_bBleedOn = true;
	for (auto&it : _nozzles)
	{
		it->onApplyForce(p, dt);
	}
	_bBleedOn = false;

	body.setBodyFrame();
	applyForce(p, (_fThrustLeft * getEngineDir()).toDouble());
}

bool AircraftEngineNozzleFeeder::bleedOn()
{
	return _bBleedOn;
}

float AircraftEngineNozzleFeeder::getEnergy() const
{
	return _fEnergy;
}

float AircraftEngineNozzleFeeder::requestThrust(float fThrust)
{
	bool bNeg = fThrust < 0.0f;
    float fAvailable = std::min(_fThrustLeft, std::fabs(fThrust));
	_fThrustLeft -= fAvailable;
	return fAvailable * (bNeg?-1:1);
}

void AircraftEngineNozzleFeeder::attachBleeder(AircraftEngineNozzleBleeder* bleeder)
{
	bleeder->attachBleeder(this);
	_nozzles.push_back(bleeder);
}

float AircraftEngineNozzleFeeder::availableThrust()
{
	return _fThrustLeft;
}
