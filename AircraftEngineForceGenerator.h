#pragma once

#include "GSForceGenerator.h"
#include "A320EngineModel.h"

class AircraftEngineForceGenerator : public GSForceGenerator
{
public:
	FORCEGENERATOR_TYPE(Type_AircraftEngine)

	class AircraftEnginePivotObject : public PivotObject
	{
	public:
		AircraftEnginePivotObject(AircraftEngineForceGenerator* pEngine);
		void applyTransform(unsigned int camID) override;

	private:
		AircraftEngineForceGenerator* _pEngine;
	};

	enum class ThrustResponse { Linear, A320Turbofan, A380Trent970, HarrierPegasus408 };

	explicit AircraftEngineForceGenerator(ThrustResponse response = ThrustResponse::Linear);

	void setRecorderHook(FlightRecorder& a) override;
    void hookA320EngineRecorder(FlightRecorder& recorder);
    void hookTurbofanRecorder(FlightRecorder& recorder, unsigned int version);
    void reset() override;
	void setMaxThrust(float value);
	void setMaxSpd(float maxMach);
	void incrDrag(float cd, float area, float n1=0.92f);
	void setEngineDir(Vector3F value);
    void setAngle(float value);
	Vector3F getEngineDir();
	float getThrustOutputPercent(bool playback = false) const;
    A320EngineState a320EngineState(bool playback) const;
    TurbofanDynamics::State turbofanState(bool playback) const;
    void setFlightIdle(bool flightIdle) { _flightIdle = flightIdle; }
    void initialiseA320FlightSpools(GSRigidBody& body);
    void initialiseTrentFlightSpools(GSRigidBody& body);

	float _angle_position;
	float _angle_velocity;
	float _thrust_percent;
	float _actual_thrust_percent;

protected:
	void onApplyForce(Particle *p, double dt) override;
	float getMaxThrustAvailable(float spd, float fHeight);
	float getCurrentThrust(Particle* p);
	void updateRotorVelPos(double dt);
    double advanceTurbofan(GSRigidBody& body, double dt);

private:
    const TurbofanDynamics::Profile* engineProfile() const;
    TurbofanDynamics::State _engineState, _recordedEngine;
    bool _flightIdle = false;
	ThrustResponse _thrustResponse;
	float _max_thrust;
	float _max_drag;
	float _vInvFrac;
	float _density0;
	float _max_spd;
	Vector3F _engine_direction;
};

