#include "stdafx.h"
#include "AircraftEngineNozzleBleeder.h"
#include "JSONRigidBody.h"
#include "AircraftEngineNozzleFeeder.h"
#include "AerodynamicDiagnostics.h"
#include <cmath>

AircraftEngineNozzleBleeder::AircraftEngineNozzleBleeder() :
    _pNozzleFeeder(nullptr),
    _bThrustPercentage(false),
	_rateOfRotation(Vector3F(70,70,70)),
    _currentDirection(Vector3F(0,0,-1))
{
}

void AircraftEngineNozzleBleeder::attachBleeder(AircraftEngineNozzleFeeder* pFeeder)
{
	_pNozzleFeeder = pFeeder;
}

void AircraftEngineNozzleBleeder::setDw(Vector3F dw)
{
	_dW = dw;
	_bThrustPercentage = false;
}

void AircraftEngineNozzleBleeder::setDirection(float x, float y, float z)
{
	_desiredRotation = Vector3F(x, y, z);
}

void AircraftEngineNozzleBleeder::setFixedDirection(float x,float y,float z)
{
    setDirection(x,y,z);
    _currentRotation=_desiredRotation;
    setPitch(x);
}

void AircraftEngineNozzleBleeder::setPitch(float pitch)
{
    _currentRotation.x = pitch;
    _actualPitchRate = 0;
    _currentDirection = QVRotate(MathSupport<float>::MakeQOrientation(_currentRotation), Vector3F(0, 0, -1));
}

void AircraftEngineNozzleBleeder::setThrustPercentage(float f)
{
	_dW.x = f;
	_bThrustPercentage = true;
}

void AircraftEngineNozzleBleeder::onApplyForce(Particle* p, double dt)
{
	if (_pNozzleFeeder == 0)
		return;

	if (_pNozzleFeeder->bleedOn() == false)
		return;

	JSONRigidBody * pBody = (JSONRigidBody*)p;
	float forceApplied(0.0f);
    float requested=0;

	float fSpeed = (float)p->velocity().Magnitude();
    if (_bThrustPercentage)
        forceApplied = _pNozzleFeeder->requestThrust(_pNozzleFeeder->availableThrust() * _dW.x);
    else if (_pNozzleFeeder->_reactionEnabled)
    {
        requested=_pilotReactionRequest;
        forceApplied=_pNozzleFeeder->requestThrust(requested*float(_pNozzleFeeder->_reactionState.scale));
    }
	else if (fSpeed <= 50.0f && dt > 0.0)
	{
		float fFraction = (50.0f - fSpeed) / 50.0f;
		fFraction *= fFraction;
		fFraction *= _pNozzleFeeder->getEnergy();

        Vector3F r = getContactPointCG(pBody->cg()).toFloat();
        float rMag = r.Magnitude();
        Vector3F f = pBody->physicalInertia() / (rMag * rMag) * (_dW ^ r) / float(dt);
        requested=fFraction * f * _currentDirection;
        forceApplied = _pNozzleFeeder->requestThrust(requested);
	}

	pBody->setBodyFrame();
    const auto force=(forceApplied * _currentDirection).toDouble();
    if (!_bThrustPercentage)
        _reactionLoad={requested,forceApplied,_currentDirection.toDouble(),force,(getContactPoint()-pBody->cg())^force};
    if (auto* capture=pBody->aerodynamicCapture(); capture && capture->collectFlow && _bThrustPercentage)
        capture->flow.loads.push_back({static_cast<int>(ForceGroup::LeftEngine),getContactPoint(),force,
                                       (getContactPoint()-pBody->cg())^force,true});
	applyForce(p, force);
}

void AircraftEngineNozzleBleeder::updateNozzleAngle(float dt)
{
	if (!(dt > 0.0f) || !std::isfinite(dt))
		return;
    _actualPitchRate=0;
    if (_currentRotation==_desiredRotation)
        return;

    const float oldPitch=_currentRotation.x;
	Vector3F rateRot = _rateOfRotation * dt;
	Vector3F diffRot = _desiredRotation - _currentRotation;

	if (std::abs(diffRot.x) < std::abs(rateRot.x))
		_currentRotation.x = _desiredRotation.x;
	else
	{
		if (diffRot.x > 0)
			_currentRotation.x += rateRot.x;
		else
			_currentRotation.x -= rateRot.x;
	}

	if (std::abs(diffRot.y) < std::abs(rateRot.y))
		_currentRotation.y = _desiredRotation.y;
	else
	{
		if( diffRot.y > 0 )
			_currentRotation.y += rateRot.y;
		else
			_currentRotation.y -= rateRot.y;
	}

	if (std::abs(diffRot.z) < std::abs(rateRot.z))
		_currentRotation.z = _desiredRotation.z;
	else
	{
		if (diffRot.z > 0)
			_currentRotation.z += rateRot.z;
		else
			_currentRotation.z -= rateRot.z;
	}

	QuarternionF q = MathSupport<float>::MakeQOrientation(_currentRotation);
	_currentDirection = QVRotate(q, Vector3F(0,0,-1));
    _actualPitchRate=(_currentRotation.x-oldPitch)/dt;
}

