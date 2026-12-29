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
{
    if (const auto* profile = engineProfile())
    {
        _max_thrust = static_cast<float>(profile->ratingNewtons);
        _engineState = TurbofanDynamics::idle(*profile);
    }
}

const TurbofanDynamics::Profile* AircraftEngineForceGenerator::engineProfile() const
{
    switch (_thrustResponse)
    {
    case ThrustResponse::A380Trent970: return &TurbofanDynamics::trent970;
    case ThrustResponse::HarrierPegasus408: return &TurbofanDynamics::pegasus408;
    default: return nullptr;
    }
}

void AircraftEngineForceGenerator::onApplyForce(Particle *p, double dt)
{
    auto& body = *static_cast<GSRigidBody*>(p);
    if (_thrustResponse != ThrustResponse::Linear)
    {
        const double thrust = advanceTurbofan(body, dt);
        body.setBodyFrame();
        applyForce(p, thrust * _engine_direction.toDouble());
        return;
    }
	updateRotorVelPos(dt);
	body.setBodyFrame();
	applyForce(p, (getCurrentThrust(p) * _engine_direction).toDouble());
}

double AircraftEngineForceGenerator::advanceTurbofan(GSRigidBody& body, double dt)
{
    const auto relativeAir = body.relativeAirflow(getWeather(), getContactPoint());
    const double altitude = body.Height();
    // The simulator's physics weather interface supplies wind. Use ISA for
    // pressure and temperature, including the tropopause at 11 km.
    const double temperature = AirProperties::Temperature(std::clamp(altitude, 0.0, 11000.0));
    const auto* profile = engineProfile();
    const double pressure = AirProperties::Pressure(altitude);
    const double speed = relativeAir.Magnitude();
    if (profile)
        TurbofanDynamics::advance(_engineState, *profile, _thrust_percent, _flightIdle, dt,
                                  pressure, temperature, speed, _max_thrust);
    else
        A320EngineModel::advance(_engineState, _thrust_percent, _flightIdle, dt, pressure, temperature, speed, _max_thrust);
    _engineState.recorded = 1;
    _recordedEngine = _engineState;
    // Keep the historic recorder fields at their original positions and types.
    const double idleN1 = profile ? profile->fan.groundIdle : A320EngineModel::groundIdleN1;
    _actual_thrust_percent = static_cast<float>(100 * std::clamp((_engineState.n1 - idleN1) / (100 - idleN1), 0.0, 1.0));
    const double fanRpm = profile ? profile->fanRpm : A320EngineModel::n1ReferenceRpm;
    _angle_velocity = static_cast<float>(_engineState.n1 * 0.01 * fanRpm * 6);
    if (std::isfinite(dt) && dt > 0)
        _angle_position = static_cast<float>(std::fmod(_angle_position + _angle_velocity * dt, 360.0));
    return _engineState.thrustNewtons;
}

AircraftEngineForceGenerator::TurbofanInverse
AircraftEngineForceGenerator::estimateTurbofanInverse(const GSRigidBody& body)
{
    const auto* profile=engineProfile();
    if (!profile)
        return {};
    const double altitude=body.Height();
    const double temperature=AirProperties::Temperature(std::clamp(altitude,0.,11000.));
    const double speed=body.relativeAirflow(getWeather(),getContactPoint()).Magnitude();
    TurbofanDynamics::State full;
    TurbofanDynamics::advance(full,*profile,100.,_flightIdle,0.,AirProperties::Pressure(altitude),
                              temperature,speed,_max_thrust);
    return {profile,full.availableThrustNewtons,full.commandedN1,
            _flightIdle?profile->fan.flightIdle:profile->fan.groundIdle};
}

double AircraftEngineForceGenerator::TurbofanInverse::throttle(double requiredThrust) const
{
    if (!profile || available<=0 || ratedN1<=idleN1 || !std::isfinite(requiredThrust))
        return 0;
    const double exponent=profile->fanExponent;
    const double idleWork=std::pow(profile->fan.groundIdle,exponent);
    const double work=std::clamp((requiredThrust/available-profile->idleThrust)/(1.-profile->idleThrust),0.,1.);
    const double desiredN1=std::pow(idleWork+(std::pow(ratedN1,exponent)-idleWork)*work,1./exponent);
    const double lever=std::clamp((desiredN1-idleN1)/(ratedN1-idleN1),0.,1.);
    return 100.*std::pow(lever,1./profile->leverExponent);
}

void AircraftEngineForceGenerator::initialiseFlightSpools(GSRigidBody& body)
{
    if (_thrustResponse != ThrustResponse::Linear)
    {
        _flightIdle = true;
        // Settle the existing response at fixed pose and airspeed without
        // applying a force or advancing the rigid-body clock.
        advanceTurbofan(body, 120.0);
    }
}

void AircraftEngineForceGenerator::reset()
{
    GSForceGenerator::reset();
    if (_thrustResponse != ThrustResponse::Linear)
    {
        const auto* profile = engineProfile();
        _engineState = profile ? TurbofanDynamics::idle(*profile) : TurbofanDynamics::State{};
        _recordedEngine = {};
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
    hookTurbofanRecorder(recorder, 4);
}

void AircraftEngineForceGenerator::hookTurbofanRecorder(FlightRecorder& recorder, unsigned int version)
{
    _recordedEngine = {};
    recorder.addOptionalDataRef(_recordedEngine.throttlePercent, false, version);
    recorder.addOptionalDataRef(_recordedEngine.commandedN1, false, version);
    recorder.addOptionalDataRef(_recordedEngine.n1, false, version);
    recorder.addOptionalDataRef(_recordedEngine.n2, false, version);
    recorder.addOptionalDataRef(_recordedEngine.thrustNewtons, false, version);
    recorder.addOptionalDataRef(_recordedEngine.availableThrustNewtons, false, version);
    recorder.addOptionalDataRef(_recordedEngine.recorded, true, version);
    if (_thrustResponse == ThrustResponse::A380Trent970)
        recorder.addOptionalDataRef(_recordedEngine.n3, false, version);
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

TurbofanDynamics::State AircraftEngineForceGenerator::turbofanState(bool playback) const
{
    return playback ? _recordedEngine : _engineState;
}

A320EngineState AircraftEngineForceGenerator::a320EngineState(bool playback) const
{
    if (!playback || _recordedEngine.recorded)
        return turbofanState(playback);

    // Older flights recorded only the normalized legacy spool proxy.
    const double spool = std::clamp(_actual_thrust_percent * 0.01, 0.0, 1.0);
    A320EngineState legacy;
    legacy.n1 = 22 + 78 * spool;
    legacy.n2 = 60 + 41 * spool * (1.6 - 0.6 * spool);
    return legacy;
}

float AircraftEngineForceGenerator::getThrustOutputPercent(bool playback) const
{
    if (_thrustResponse == ThrustResponse::Linear)
        return _actual_thrust_percent;
    if (playback && !_recordedEngine.recorded)
    {
        if (_thrustResponse != ThrustResponse::A320Turbofan)
            return _actual_thrust_percent;
        const double spool = std::clamp(_actual_thrust_percent * 0.01, 0.0, 1.0);
        return static_cast<float>(2.5 + 97.5 * spool * spool);
    }
    const auto& state = playback ? _recordedEngine : _engineState;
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
