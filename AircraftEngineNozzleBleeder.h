#pragma once

#include "GSForceGenerator.h"

class AircraftEngineNozzleFeeder;

class AircraftEngineNozzleBleeder : public GSForceGenerator
{
	friend class AircraftEngineNozzleFeeder;
	FORCEGENERATOR_TYPE(Type_AircraftEngine)
public:

    struct ReactionLoad
    {
        float requested=0, delivered=0;
        Vector3D direction, force, moment;
    };
    const ReactionLoad& reactionLoad() const { return _reactionLoad; }

	AircraftEngineNozzleBleeder();
	
	void setDirection(float x, float y, float z);
    void setFixedDirection(float x,float y,float z);
	void setDw(Vector3F);
	void setThrustPercentage(float);
    float pitch() const { return _currentRotation.x; }
    float commandedPitch() const { return _desiredRotation.x; }
    float pitchRateLimit() const { return _rateOfRotation.x; }
    float actualPitchRate() const { return _actualPitchRate; }
    void setPitch(float pitch);

protected:
	void updateNozzleAngle(float dt);
	void attachBleeder(AircraftEngineNozzleFeeder*);

	void onApplyForce(Particle *p, double dt) override;

private:
	AircraftEngineNozzleFeeder* _pNozzleFeeder;
	bool _bThrustPercentage;
	Vector3F _rateOfRotation;
	Vector3F _currentRotation;
	Vector3F _desiredRotation;

	Vector3F _currentDirection;
	Vector3F _dW;
    float _actualPitchRate=0;
    ReactionLoad _reactionLoad;
    float _pilotReactionRequest=0;
};
