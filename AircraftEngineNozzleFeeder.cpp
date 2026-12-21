#include "stdafx.h"
#include "AircraftEngineNozzleBleeder.h"
#include "AircraftEngineNozzleFeeder.h"
#include "GSRigidBody.h"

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

void AircraftEngineNozzleFeeder::setEnergy(float f)
{
    _fEnergy = std::max(std::min(1.0f, f), 0.0f);
}

float AircraftEngineNozzleFeeder::getEnergy()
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
