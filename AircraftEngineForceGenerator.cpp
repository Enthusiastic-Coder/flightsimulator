#include "stdafx.h"
#include "AircraftEngineForceGenerator.h"
#include "AirProperties.h"
#include "GSRigidBody.h"
#include "OpenGLPipeline.h"
#include <algorithm>
#include <cmath>

AircraftEngineForceGenerator::AircraftEngineForceGenerator(ThrustResponse response) :
    _angle_position(0.0),
    _angle_velocity(0.0),
    _thrust_percent(0.0),
	_actual_thrust_percent(0.0),
	_thrustResponse(response),
	_max_thrust(response == ThrustResponse::A320Turbofan ? A320EngineModel::ratedThrustNewtons : 0.0),
    _max_drag(0.0f),
	_vInvFrac(1.0f),
    _density0(AirProperties::Density(0)),
    _max_spd(0.0f),
	_engine_direction(Vector3F(0,0,-1))
{ }

void AircraftEngineForceGenerator::onApplyForce(Particle *p, double dt)
{
    auto& body = *static_cast<GSRigidBody*>(p);
    if (_thrustResponse == ThrustResponse::A320Turbofan)
    {
        applyA320Thrust(body, dt);
        return;
    }
	updateRotorVelPos(dt);
	body.setBodyFrame();
	applyForce(p, (getCurrentThrust(p) * _engine_direction).toDouble());
}

void AircraftEngineForceGenerator::applyA320Thrust(GSRigidBody& body, double dt)
{
    auto relativeAir = body.getTotalBodyVelocity(getContactPoint());
    if (auto* weather = getWeather())
        relativeAir -= body.toLocalGroundFrame(weather->getWindFromPosition(getContactPoint()));
    const double altitude = body.Height();
    // The simulator's physics weather interface supplies wind. Use ISA for
    // pressure and temperature, including the tropopause at 11 km.
    const double temperature = AirProperties::Temperature(std::clamp(altitude, 0.0, 11000.0));
    A320EngineModel::advance(_a320Engine, _thrust_percent, _flightIdle, dt, AirProperties::Pressure(altitude),
                             temperature, relativeAir.Magnitude(), _max_thrust);
    _a320Engine.recorded = 1;
    _recordedA320Engine = _a320Engine;
    // Keep the historic recorder fields at their original positions and types.
    constexpr double idleN1 = A320EngineModel::groundIdleN1;
    _actual_thrust_percent = static_cast<float>(100 * std::clamp((_a320Engine.n1 - idleN1) / (100 - idleN1), 0.0, 1.0));
    _angle_velocity = static_cast<float>(_a320Engine.n1 * 0.01 * A320EngineModel::n1ReferenceRpm * 6);
    if (std::isfinite(dt) && dt > 0)
        _angle_position = static_cast<float>(std::fmod(_angle_position + _angle_velocity * dt, 360.0));
    body.setBodyFrame();
    applyForce(&body, _a320Engine.thrustNewtons * _engine_direction.toDouble());
}

void AircraftEngineForceGenerator::reset()
{
    GSForceGenerator::reset();
    if (_thrustResponse == ThrustResponse::A320Turbofan)
    {
        _a320Engine = {};
        _recordedA320Engine = {};
        _flightIdle = false;
        _actual_thrust_percent = 0;
        _angle_position = 0;
        _angle_velocity = 0;
    }
}

void AircraftEngineForceGenerator::setRecorderHook(FlightRecorder& a)
{
	GSForceGenerator::setRecorderHook(a);
	a.addDataRef(_actual_thrust_percent);
	a.addDataRef(_angle_position);
}

void AircraftEngineForceGenerator::hookA320EngineRecorder(FlightRecorder& recorder)
{
    constexpr unsigned int version = 4;
    _recordedA320Engine = {};
    recorder.addOptionalDataRef(_recordedA320Engine.throttlePercent, false, version);
    recorder.addOptionalDataRef(_recordedA320Engine.commandedN1, false, version);
    recorder.addOptionalDataRef(_recordedA320Engine.n1, false, version);
    recorder.addOptionalDataRef(_recordedA320Engine.n2, false, version);
    recorder.addOptionalDataRef(_recordedA320Engine.thrustNewtons, false, version);
    recorder.addOptionalDataRef(_recordedA320Engine.availableThrustNewtons, false, version);
    recorder.addOptionalDataRef(_recordedA320Engine.recorded, true, version);
}

void AircraftEngineForceGenerator::setMaxThrust(float value)
{
	_max_thrust = value;
}

void AircraftEngineForceGenerator::setEngineDir(Vector3F value)
{
    _engine_direction = value;
}

void AircraftEngineForceGenerator::setAngle(float value)
{
    _angle_position = value;
}

Vector3F AircraftEngineForceGenerator::getEngineDir()
{
	return _engine_direction;
}

void AircraftEngineForceGenerator::setMaxSpd(float maxMach)
{
	_max_spd = AirProperties::SpeedOfSound(0, 0) * maxMach;
}

void AircraftEngineForceGenerator::incrDrag(float cd, float area, float n1)
{
	_max_drag += 0.5f * cd * _density0 * _max_spd * _max_spd * area;
	_vInvFrac = (_max_thrust * _max_spd) / (_max_thrust - _max_drag / n1);
}

float AircraftEngineForceGenerator::getMaxThrustAvailable(float spd, float fHeight)
{
	return (1.0f - spd / _vInvFrac) * AirProperties::Density(fHeight) / _density0 * _max_thrust;
}

A320EngineState AircraftEngineForceGenerator::a320EngineState(bool playback) const
{
    if (!playback)
        return _a320Engine;
    if (_recordedA320Engine.recorded)
        return _recordedA320Engine;

    // Older flights recorded only the normalized legacy spool proxy.
    const double spool = std::clamp(_actual_thrust_percent * 0.01, 0.0, 1.0);
    A320EngineState legacy;
    legacy.n1 = 22 + 78 * spool;
    legacy.n2 = 60 + 41 * spool * (1.6 - 0.6 * spool);
    return legacy;
}

float AircraftEngineForceGenerator::getThrustOutputPercent(bool playback) const
{
    if (_thrustResponse != ThrustResponse::A320Turbofan)
        return _actual_thrust_percent;
    if (playback && !_recordedA320Engine.recorded)
    {
        const double spool = std::clamp(_actual_thrust_percent * 0.01, 0.0, 1.0);
        return static_cast<float>(2.5 + 97.5 * spool * spool);
    }
    const auto& state = playback ? _recordedA320Engine : _a320Engine;
    return state.availableThrustNewtons > 0
        ? static_cast<float>(100 * state.thrustNewtons / state.availableThrustNewtons) : 0;
}

float AircraftEngineForceGenerator::getCurrentThrust(Particle * p)
{
	double height = static_cast<GSRigidBody*>(p)->Height();
	double ias = AirProperties::Airspeed(p->velocity().Magnitude(), height, 0);
    return getMaxThrustAvailable(ias, height) * std::max(_actual_thrust_percent - 30, 0.0f) / 70.0f;
}

void AircraftEngineForceGenerator::updateRotorVelPos(double dt)
{
	float fDegPerSec = 20.0f;

	double req_velocity = fDegPerSec * _actual_thrust_percent / 100.0f * 360.0f * dt;

	if (fabs(_angle_velocity - req_velocity) < dt)
		_angle_velocity = req_velocity;
	else if (_angle_velocity < req_velocity)
		_angle_velocity += dt;
	else
		_angle_velocity -= dt;

	if (fabs(_actual_thrust_percent - _thrust_percent) < dt * fDegPerSec)
		_actual_thrust_percent = _thrust_percent;
	else if (_actual_thrust_percent < _thrust_percent)
		_actual_thrust_percent += dt * fDegPerSec;
	else
		_actual_thrust_percent -= dt * fDegPerSec;

	_angle_position += _angle_velocity;

}

////////////////////////////////////////////////////////////////

AircraftEngineForceGenerator::AircraftEnginePivotObject::AircraftEnginePivotObject(AircraftEngineForceGenerator* pEngine)
	:_pEngine(pEngine) {}

void AircraftEngineForceGenerator::AircraftEnginePivotObject::applyTransform(unsigned int camID)
{
	OpenGLMatrixStack& mv = OpenGLPipeline::Get(camID).GetModel();

	mv.Top().Translate(getT());
	mv.Top().RotateModel(_pEngine->_angle_position, getR());
	mv.Top().Translate(-getT());
}
