#include "stdafx.h"
#include <algorithm>
#include <array>
#include <cmath>
#include "AirProperties.h"
#include "QtKeyState.h"
#include "BA320RigidBody.h"
#include "AircraftHighLift.h"
#include "JSONRigidBodyBuilder.h"
#include "A320HighLiftReference.h"
#include "WorldSystem.h"
#include "TrackerAircraftExterior.h"

#include <iostream>
namespace
{
using Config = A320HighLiftConfig;
constexpr float fullFlapDegrees = 35.0f; // CFM56-5B. Use 40 degrees for the V2500 variant.
constexpr std::array<float, 6> flapAngles{0, 0, 10, 15, 20, fullFlapDegrees};
constexpr std::array<float, 6> slatAngles{0, 18, 18, 22, 22, 27};
constexpr float actuatorTravelSeconds = 10.0f / 1.4f; // Previous full-travel timing.

double aerodynamicProgress(const A320HighLiftState& state)
{
    // Map actual angles to the existing reference curve stations. Repeated
    // targets allow slats-only CONF 1 and the shared slat position of 2/3.
    const auto progress = [](float angle, const auto& stations) {
        angle = std::clamp(angle, stations.front(), stations.back());
        for (std::size_t i = 1; i < stations.size(); ++i)
            if (angle < stations[i])
                return i - 1 + double(angle - stations[i - 1]) / (stations[i] - stations[i - 1]);
        return double(stations.size() - 1);
    };
    return std::min(progress(state.flap, flapAngles), progress(state.slat, slatAngles));
}
}

float A320HighLiftState::targetFlap() const { return flapAngles[configuration]; }
float A320HighLiftState::targetSlat() const { return slatAngles[configuration]; }

void A320WakeWing::onApplyForce(Particle* particle, double dt)
{
    AeroForceGenerator::onApplyForce(particle, dt);

    Vector3D sum;
    double totalArea = 0.0;
    for (std::size_t s = 0; s < size(); ++s)
        for (std::size_t e = 0; e < element(s)->size(); ++e)
        {
            auto* strip = element(s)->element(e);
            for (std::size_t l = 0; l < strip->size(); ++l)
            {
                const auto* panel = strip->element(l);
                const auto& wash = panel->getDownWash();
                if (std::isfinite(wash.x) && std::isfinite(wash.y) && std::isfinite(wash.z))
                {
                    sum += wash * static_cast<double>(panel->getArea());
                    totalArea += panel->getArea();
                }
            }
        }
    _wake = totalArea > 0.0 ? sum / totalArea : Vector3D();
}

BAAirbus320CustomForceGenerator::BAAirbus320CustomForceGenerator() {}

void BAAirbus320CustomForceGenerator::onApplyForce(Particle *p, double dt)
{
#ifdef WIN32
    float goodForce = 200000.0f;
    JSONRigidBody& body = *reinterpret_cast<JSONRigidBody*>(p);

    if (getWorld()->focusedRigidBody() != p)
        return;

    body.setBodyFrame();

    auto *pFW = body.forceGenerator( std::string("front_wheel") );
    auto *pLW = body.forceGenerator( std::string("left_wheel") );
    auto *pRW = body.forceGenerator( std::string("right_wheel") );

    // Timing
    // debug 0.05 ms  60 queries a millisecond
    // release 0.01 ms 300 queries a millisecond.


    if( simulatorKeyDown(Qt::Key_L) )
        body.applyForce( Vector3D(0,0,0), body.toLocalGroundFrame(Vector3D(0, goodForce*3 ,0)));

    if( simulatorKeyDown(Qt::Key_NumberSign) )
        body.applyForce( pFW->getContactPointCG(body.cg()), Vector3D(0,goodForce/2,0));

    if( simulatorKeyDown(Qt::Key_1) )
        body.applyForce( pLW->getContactPointCG(body.cg()), Vector3D(0,goodForce,0));

    if( simulatorKeyDown(Qt::Key_2) )
        body.applyForce( pRW->getContactPointCG(body.cg()), Vector3D(0,goodForce,0));

    if( simulatorKeyDown(Qt::Key_J) )
        body.applyForce( Vector3D(0,8.74f,18.25f), Vector3D(goodForce, 0 ,0)/4.0);

    if( simulatorKeyDown(Qt::Key_K) )
        body.applyForce( Vector3D(0,8.74f,18.25f), Vector3D(-goodForce, 0 ,0)/4.0);

    if( simulatorKeyDown(Qt::Key_I) )
    {
        body.applyForce( Vector3D(-5.86f,-1.75,-1.1f), Vector3D(0, 0,-goodForce));
        body.applyForce( Vector3D(5.86f,-1.75,-1.1f), Vector3D(0, 0,-goodForce));
    }

    if( simulatorKeyDown(Qt::Key_M) )
    {
        body.applyForce( Vector3D(-3.74f,0,0.32f), Vector3D(0, 0, goodForce));
        body.applyForce( Vector3D(3.74f,0,0.32f), Vector3D(0, 0, goodForce));
    }
#endif
}


BAAirbus320JSONRigidBody::BAAirbus320JSONRigidBody(std::string name, Airport airport) :
    TrackerAirbusRigidBody(name, TrackerAircraftExterior::Type::A320),
    //_windTunnel(_left_wing,_right_wing),
    _vertical_tail(&_rudderAoaData),
    _left_wing(&_wingAoaData,true),
    _right_wing(&_wingAoaData, true),
    _left_tail_wing(&_elevatorAoaData),
    _right_tail_wing(&_elevatorAoaData),
    _airport(airport)
{
    setMass( 42800 );

#pragma region CONTACTS CONFIGURATION
    _front_wheel.spring().setChannelMass( 12891.0f);
    _front_wheel.setContactPoint( Vector3D(0, 0.66f, -12.33f ));

    _front_wheel.spring().setMinimumDistance( 0.36f );
    _front_wheel.spring().setEquilibriumDistance( 0.56f );
    _front_wheel.spring().setLength( 0.77f);
    _front_wheel.spring().setRestitution( 0.1f );

    _front_wheel.spring().setSpringFriction( 35000.0f );
    _front_wheel.spring().setSpringMass( 300.0f );
    _front_wheel.spring().setContactFrictionCoefficient(15.0);
    _front_wheel.spring().calculateSpringConstant();
    _front_wheel.spring().setWheelRadius( 0.4f );
    _front_wheel.spring().setWheelRadius( 0.518347f );

    _left_wheel.spring().setChannelMass( 14954.5f );
    _left_wheel.setContactPoint( Vector3D(-3.66f, 0.12f+ 0.66f, 0.44f ));

    _left_wheel.spring().setMinimumDistance( 0.56f );
    _left_wheel.spring().setEquilibriumDistance( 0.76f );
    _left_wheel.spring().setLength( 0.97f );
    _left_wheel.spring().setRestitution( 0.1f );
    _left_wheel.spring().setSpringFriction( 35000.0f );
    _left_wheel.spring().setSpringMass( 300.0f );
    _left_wheel.spring().setContactFrictionCoefficient(15.0);

    _left_wheel.spring().setRestitution( 0.8f );

    _left_wheel.spring().calculateSpringConstant();
    _left_wheel.spring().setWheelRadius( 0.6363f );

    _right_wheel.spring().setChannelMass( 14954.5f );
    _right_wheel.setContactPoint( Vector3D(3.66f, 0.12f+ 0.66f, 0.44f ));
    _right_wheel.spring().setMinimumDistance( 0.56f );
    _right_wheel.spring().setEquilibriumDistance( 0.76f );
    _right_wheel.spring().setLength( 0.97f );
    _right_wheel.spring().setRestitution( 0.1f );
    _right_wheel.spring().setSpringFriction( 35000.0f );
    _right_wheel.spring().setSpringMass( 300.0f );
    _right_wheel.spring().setContactFrictionCoefficient(15.0);
    _right_wheel.spring().setRestitution( 0.8f );

    _right_wheel.spring().calculateSpringConstant();
    _right_wheel.spring().setWheelRadius( 0.6363f );

    //////////////////////////////////////////////
    _left_engine_under_pod.spring().setChannelMass(getMass()/2);
    _left_engine_under_pod.setContactPoint( Vector3D(-5.83f,0.6f,-4.13f) );
    _left_engine_under_pod.spring().setMinimumDistance( 0.2f );
    _left_engine_under_pod.spring().setEquilibriumDistance( 0.4f );
    _left_engine_under_pod.spring().setLength( 0.6f );

    _left_engine_under_pod.spring().setMinimumDistance( 0.1 );
    _left_engine_under_pod.spring().setEquilibriumDistance( 0.15 );
    _left_engine_under_pod.spring().setLength( 0.2 );

    _left_engine_under_pod.spring().setSpringMass( 300.0f );
    _left_engine_under_pod.spring().setContactFrictionCoefficient( 20.0f );
    _left_engine_under_pod.spring().calculateSpringConstant();

    // Right Engine
    _right_engine_under_pod.spring().setChannelMass(getMass() / 2);
    _right_engine_under_pod.setContactPoint( Vector3D(5.83f,0.6f,-4.13f) );
    _right_engine_under_pod.spring().setMinimumDistance( 0.2f );
    _right_engine_under_pod.spring().setEquilibriumDistance( 0.4f );
    _right_engine_under_pod.spring().setLength( 0.6f );

    _right_engine_under_pod.spring().setMinimumDistance( 0.1 );
    _right_engine_under_pod.spring().setEquilibriumDistance( 0.15 );
    _right_engine_under_pod.spring().setLength( 0.2 );

    _right_engine_under_pod.spring().setSpringMass( 300.0f );
    _right_engine_under_pod.spring().setContactFrictionCoefficient( 20.0f );
    _right_engine_under_pod.spring().calculateSpringConstant();

    // Rear Body
    _lower_rear_body.spring().setChannelMass(getMass() / 4);
    _lower_rear_body.setContactPoint( Vector3D(0.0f,2.5f, 13.36f) );
    _lower_rear_body.spring().setMinimumDistance( 0.2f );
    _lower_rear_body.spring().setEquilibriumDistance( 0.4f );
    _lower_rear_body.spring().setLength( 0.8f );
    _lower_rear_body.spring().setSpringMass( 300.0f );
    _lower_rear_body.spring().setContactFrictionCoefficient( 20.0f );
    _lower_rear_body.spring().calculateSpringConstant();

    //////////////////////////////////////////
    float m = getMass() / 20;
    _left_wing_horiz.spring().setChannelMass(m);
    _left_wing_horiz.setContactPoint( Vector3D(-17.7f,4.1f,4.94f) );
    _left_wing_horiz.spring().setMinimumDistance( 0.1f );
    _left_wing_horiz.spring().setEquilibriumDistance( 0.2f );
    _left_wing_horiz.spring().setLength( 0.8f);
    _left_wing_horiz.spring().setSpringMass( 300.0f );
    _left_wing_horiz.spring().setContactFrictionCoefficient( 20.0f );
    _left_wing_horiz.spring().calculateSpringConstant();

    _right_wing_horiz.spring().setChannelMass(m);
    _right_wing_horiz.setContactPoint( Vector3D(17.7f,4.1f,4.94f) );
    _right_wing_horiz.spring().setMinimumDistance( 0.1f );
    _right_wing_horiz.spring().setEquilibriumDistance( 0.2f );
    _right_wing_horiz.spring().setLength( 0.8f);
    _right_wing_horiz.spring().setSpringMass( 300.0f );
    _right_wing_horiz.spring().setContactFrictionCoefficient( 20.0f );
    _right_wing_horiz.spring().calculateSpringConstant();

    //////////////////////////////////////////

    //////////////////////////////////////////
    _left_tail_horiz.spring().setChannelMass(getMass()/8);
    _left_tail_horiz.setContactPoint( Vector3D(-6.43f,5.23f,19.46f) );
    _left_tail_horiz.spring().setMinimumDistance( 0.5f );
    _left_tail_horiz.spring().setEquilibriumDistance( 0.6f );
    _left_tail_horiz.spring().setLength( 0.8f);
    _left_tail_horiz.spring().setSpringMass( 300.0f );
    _left_tail_horiz.spring().setContactFrictionCoefficient( 20.0f );
    _left_tail_horiz.spring().calculateSpringConstant();

    _right_tail_horiz.spring().setChannelMass(getMass() / 8);
    _right_tail_horiz.setContactPoint( Vector3D(6.43f,5.23f,19.46f) );
    _right_tail_horiz.spring().setMinimumDistance( 0.5f );
    _right_tail_horiz.spring().setEquilibriumDistance( 0.6f );
    _right_tail_horiz.spring().setLength( 0.8f);
    _right_tail_horiz.spring().setSpringMass( 300.0f );
    _right_tail_horiz.spring().setContactFrictionCoefficient( 20.0f );
    _right_tail_horiz.spring().calculateSpringConstant();

    //////////////////////////////////////////

    _above_nose.spring().setChannelMass(getMass()/4.0f);
    _above_nose.setContactPoint( Vector3D(0.0f,6.00f,-12.12f) );
    _above_nose.spring().setMinimumDistance( 0.2f );
    _above_nose.spring().setEquilibriumDistance( 0.6f );
    _above_nose.spring().setLength( 0.8f);
    _above_nose.spring().setSpringMass( 300.0f );
    _above_nose.spring().setContactFrictionCoefficient( 20.0f );
    _above_nose.spring().calculateSpringConstant();

    _front_nose.spring().setChannelMass(getMass() / 8);
    _front_nose.setContactPoint( Vector3D(0.0f,3.31f,-17.38f) );
    _front_nose.spring().setMinimumDistance( 0.2f );
    _front_nose.spring().setEquilibriumDistance( 0.6f );
    _front_nose.spring().setLength( 0.8f);
    _front_nose.spring().setSpringMass( 300.0f );
    _front_nose.spring().setContactFrictionCoefficient( 20.0f );
    _front_nose.spring().calculateSpringConstant();

    _rear_body.spring().setChannelMass(getMass() / 8);
    _rear_body.setContactPoint( Vector3D(0.0f,5.07f,20.30f) );
    _rear_body.spring().setMinimumDistance( 0.2f );
    _rear_body.spring().setEquilibriumDistance( 0.6f );
    _rear_body.spring().setLength( 0.8f);
    _rear_body.spring().setSpringMass( 300.0f );
    _rear_body.spring().setContactFrictionCoefficient( 20.0f );
    _rear_body.spring().calculateSpringConstant();

    _above_vtail.spring().setChannelMass(getMass()/6.0f);
    _above_vtail.setContactPoint( Vector3D(0.0f,12.10f,19.0f) );
    _above_vtail.spring().setMinimumDistance( 0.2f );
    _above_vtail.spring().setEquilibriumDistance( 0.4f );
    _above_vtail.spring().setLength( 0.6f);
    _above_vtail.spring().setSpringMass( 300 );
    _above_vtail.spring().setContactFrictionCoefficient( 20.0f );
    _above_vtail.spring().calculateSpringConstant();

    _left_engine.setContactPoint( Vector3D(-5.82f, 1.71f, -5.07f ) );
    _right_engine.setContactPoint( Vector3D(5.82f, 1.71f, -5.07f ) );
    _front_wheel.spring().setDrivingState( SpringModel::DrivingState::NEUTRAL );
#pragma endregion

    addForceGenerators();
    initSpeedAndPos();
}

bool BAAirbus320JSONRigidBody::onMouseWheel(int wheelDelta)
{
    setPower(getPower(0) + wheelDelta);
    return true;
}

bool BAAirbus320JSONRigidBody::toggleLandingGear()
{
    return getState() != STATE::PLAYBACK && _landingGear.toggle(*this);
}

LandingGearState BAAirbus320JSONRigidBody::landingGearState()
{
    return _landingGear.state(getState() == STATE::PLAYBACK);
}

void BAAirbus320JSONRigidBody::setRecorderHook(FlightRecorder& recorder)
{
    JSONRigidBody::setRecorderHook(recorder);
    _landingGear.setRecorderHook(recorder);
}

void BAAirbus320JSONRigidBody::hookAdditionalReplayChannels(FlightRecorder& recorder)
{
    _left_engine.hookA320EngineRecorder(recorder);
    _right_engine.hookA320EngineRecorder(recorder);
    constexpr unsigned int version = 5;
    const auto live = _highLift;
    _highLift = {}; // Missing channels in older files must use the legacy reconstruction.
    recorder.addOptionalDataRef(_highLift.lever, true, version, 4);
    recorder.addOptionalDataRef(_highLift.configuration, true, version, 5);
    recorder.addOptionalDataRef(_highLift.flap, false, version);
    recorder.addOptionalDataRef(_highLift.slat, false, version);
    recorder.addOptionalDataRef(_highLift.available, true, version);
    _highLift = live;
}

A320HighLiftState BAAirbus320JSONRigidBody::highLiftState() const
{
    if (_highLift.available)
        return _highLift;

    // Tracks without high-lift channels only stored the former scaled flap actuator.
    // Reconstruct its historical combined configuration for display/replay.
    const float progress = std::clamp((_left_wing.element(0)->controlSurfaceN(1)->getDeflection()
        + _left_wing.element(1)->controlSurfaceN(0)->getDeflection()) / 4.0f, 0.0f, 5.0f);
    const int low = static_cast<int>(progress);
    const int high = std::min(low + 1, 5);
    const int configuration = static_cast<int>(std::round(progress));
    return {std::max(0, configuration - 1), configuration,
            static_cast<float>(A320HighLiftReference::interpolate(flapAngles[low], flapAngles[high], progress - low)),
            static_cast<float>(A320HighLiftReference::interpolate(slatAngles[low], slatAngles[high], progress - low)), 0};
}

AircraftExteriorPose BAAirbus320JSONRigidBody::exteriorPose()
{
    auto pose = _landingGear.pose(getState() == STATE::PLAYBACK);
    pose.elevatorLeft = _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.elevatorRight = _right_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.rudder = _vertical_tail.element(0)->controlSurfaceN(0)->getDeflection();
    const auto highLift = highLiftState();
    pose.flapLeft = pose.flapRight = highLift.flap;
    pose.slatLeft = pose.slatRight = highLift.slat;
    return pose;
}

AerodynamicCapture* BAAirbus320JSONRigidBody::takeAerodynamicCapture()
{
    if (!_diagnosticRequested)
        return nullptr;
    _diagnosticRequested = false;
    return &_diagnostics;
}

std::optional<AerodynamicSnapshot> BAAirbus320JSONRigidBody::consumeAerodynamicSnapshot()
{
    if (!_diagnosticReady)
        return std::nullopt;
    _diagnosticReady = false;
    return _diagnostics.snapshot;
}

void BAAirbus320JSONRigidBody::publishAerodynamicCapture()
{
    if (getState() == STATE::RECORDING)
    {
        const auto& recorder = getFlightRecorder();
        if (recorder.hasRecording() && recorder.totalTime() == recorder.timeSoFar())
            _diagnostics.snapshot.nativeRecordingSeconds = recorder.timeSoFar();
    }
    _diagnosticReady = true;
}

ForceGroup BAAirbus320JSONRigidBody::aerodynamicGroup(const GSForceGenerator& generator) const
{
    const std::pair<const GSForceGenerator*, ForceGroup> known[] = {
        {&_left_wing, ForceGroup::LeftWing}, {&_right_wing, ForceGroup::RightWing},
        {&_left_tail_wing, ForceGroup::LeftTail}, {&_right_tail_wing, ForceGroup::RightTail},
        {&_vertical_tail, ForceGroup::Fin}, {&_left_engine, ForceGroup::LeftEngine},
        {&_right_engine, ForceGroup::RightEngine}, {&_gravityFG, ForceGroup::Gravity},
        {&_front_wheel, ForceGroup::Ground}, {&_left_wheel, ForceGroup::Ground}, {&_right_wheel, ForceGroup::Ground},
        {&_left_engine_under_pod, ForceGroup::Ground}, {&_right_engine_under_pod, ForceGroup::Ground},
        {&_lower_rear_body, ForceGroup::Ground}, {&_left_wing_horiz, ForceGroup::Ground},
        {&_right_wing_horiz, ForceGroup::Ground}, {&_left_tail_horiz, ForceGroup::Ground},
        {&_right_tail_horiz, ForceGroup::Ground}, {&_above_nose, ForceGroup::Ground},
        {&_above_vtail, ForceGroup::Ground}, {&_front_nose, ForceGroup::Ground}, {&_rear_body, ForceGroup::Ground}
    };
    for (const auto& entry : known)
        if (entry.first == &generator)
            return entry.second;
    return ForceGroup::Other;
}

void BAAirbus320JSONRigidBody::readAerodynamicState(AerodynamicCapture& capture, double dt)
{
    auto& sample = capture.snapshot;
    auto relativeAir = velocityBody();
    if (auto* weather = _custom_fg.getWeather())
        relativeAir -= toLocalGroundFrame(weather->getWindFromPosition(Vector3D()));
    sample.simulationSeconds = _diagnosticSimulationSeconds + dt;
    sample.altitude = Height();
    sample.density = AirProperties::Density(sample.altitude);
    sample.tas = relativeAir.Magnitude();
    constexpr double metresPerSecondPerKnot = 0.514444;
    sample.ias = AirProperties::Airspeed(sample.tas / metresPerSecondPerKnot, sample.altitude, 0) * metresPerSecondPerKnot;
    const auto ground = QVRotate(~getQGps(), velocity());
    sample.groundSpeed = std::hypot(ground.x, ground.z);
    sample.mach = sample.tas / AirProperties::SpeedOfSound(sample.altitude, 0);
    sample.dynamicPressure = 0.5 * sample.density * sample.tas * sample.tas;
    if (sample.tas > 1e-6)
    {
        sample.aoa = RadiansToDegrees(std::atan2(-relativeAir.y, -relativeAir.z));
        sample.sideslip = RadiansToDegrees(std::asin(std::clamp(relativeAir.x / sample.tas, -1.0, 1.0)));
    }
    sample.mass = getMass();
    sample.cg = cg();
    sample.rates = angularVelocity();
    const auto highLift = highLiftState();
    sample.flapLever = highLift.lever;
    sample.flapConfiguration = highLift.configuration;
    sample.flap = highLift.flap;
    sample.slat = highLift.slat;
    sample.elevatorLeft = _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
    sample.elevatorRight = _right_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
    sample.trimLeft = _left_tail_wing.controlSurface0()->getDeflection();
    sample.trimRight = _right_tail_wing.controlSurface0()->getDeflection();
    sample.engines = {engineState(true), engineState(false)};
    const auto gear = _landingGear.state(false);
    sample.gearExtension = gear.extension;
    sample.gearCommandedDown = gear.commandedDown;
}

void BAAirbus320JSONRigidBody::update(double dt)
{
    JSONRigidBody::update(dt);
    _landingGear.update(dt);
    const bool flightIdle = !mainGearOnGround();
    _left_engine.setFlightIdle(flightIdle);
    _right_engine.setFlightIdle(flightIdle);
    _diagnosticSimulationSeconds += dt;
    updateHighLift(dt);
}

void BAAirbus320JSONRigidBody::reset()
{
    _diagnosticRequested = false;
    _diagnosticReady = false;
    JSONRigidBody::reset();
    _landingGear.reset();
    _highLift = {};
    updateHighLift(0.0);
}

bool BAAirbus320JSONRigidBody::mainGearOnGround()
{
    return _landingGear.state(false).downLocked()
        && (_left_wheel.spring().isGroundContact() || _right_wheel.spring().isGroundContact());
}

double BAAirbus320JSONRigidBody::highLiftAirspeed()
{
    auto velocity = velocityBody();
    if (auto* weather = _custom_fg.getWeather())
        velocity -= toLocalGroundFrame(weather->getWindFromPosition(Vector3D()));
    return AirProperties::Airspeed(velocity.Magnitude(), Height(), 0) / 0.514444;
}

void BAAirbus320JSONRigidBody::updateHighLift(double dt)
{
    if (_highLift.lever == 1)
    {
        const double speed = highLiftAirspeed();
        if (speed >= 210.0)
            _highLift.configuration = static_cast<int>(Config::One);
        else if (speed <= 100.0)
            _highLift.configuration = static_cast<int>(Config::OnePlusF);
    }

    const auto move = [dt](float angle, float target, float fullTravel) {
        const float limit = static_cast<float>(std::max(dt, 0.0)) * fullTravel / actuatorTravelSeconds;
        return advanceHighLiftSurface(angle, target, limit);
    };
    _highLift.available = 1;
    _highLift.flap = move(_highLift.flap, _highLift.targetFlap(), fullFlapDegrees);
    _highLift.slat = move(_highLift.slat, _highLift.targetSlat(), slatAngles.back());
    for (auto* wing : {&_left_wing, &_right_wing})
    {
        for (auto* flap : {wing->element(0)->controlSurfaceN(1), wing->element(1)->controlSurfaceN(0)})
            if (flap->getDeflection() != _highLift.flap)
                flap->setDeflection(_highLift.flap);
    }
}

float BAAirbus320JSONRigidBody::getPower(int engine)
{
    if (engine < 0 || engine > 1)
        return 0.0f;

    if (engine == 1)
        return _left_engine._thrust_percent;

    return _right_engine._thrust_percent;
}

float BAAirbus320JSONRigidBody::getPowerOutput(int engine)
{
    if (engine < 0 || engine > 1)
        return 0.0f;

    if (engine == 1)
        return _left_engine.getThrustOutputPercent(getState() == STATE::PLAYBACK);

    return _right_engine.getThrustOutputPercent(getState() == STATE::PLAYBACK);
}

A320EngineState BAAirbus320JSONRigidBody::engineState(bool left, bool playback) const
{
    const auto& engine = left ? _left_engine : _right_engine;
    return engine.a320EngineState(playback);
}

void BAAirbus320JSONRigidBody::setPower(float value)
{
    if (std::isfinite(value) && getState() != STATE::PLAYBACK)
    {
        _left_engine._thrust_percent = std::clamp(value, 0.0f, 100.0f);
        _right_engine._thrust_percent = _left_engine._thrust_percent;
    }
}

void BAAirbus320JSONRigidBody::applyBrakes(float dt, bool bShift)
{
    double max_decel = 6.0f;
    double max_accel = 6.0f;
   // max_decel = 12.0f;

    max_decel = 3.0f;

    if( bShift )
    {
        _left_wheel.spring().setDrivingState( SpringModel::DrivingState::BRAKE );
        _right_wheel.spring().setDrivingState( SpringModel::DrivingState::BRAKE );
    }
    else
    {
        _left_wheel.spring().setDrivingState( SpringModel::DrivingState::NEUTRAL );
        _right_wheel.spring().setDrivingState( SpringModel::DrivingState::NEUTRAL );

        if( _left_wheel.spring().getWheelSpeed()  > 0 )
            _left_wheel.spring().incrWheelSpeed( - std::min( max_decel * dt, _left_wheel.spring().getWheelSpeed() ));
        else
            _left_wheel.spring().incrWheelSpeed( std::min( max_decel * dt, (-_left_wheel.spring().getWheelSpeed()) ));

        if( _right_wheel.spring().getWheelSpeed()  > 0 )
            _right_wheel.spring().incrWheelSpeed( - std::min( max_decel * dt, _right_wheel.spring().getWheelSpeed() ));
        else
            _right_wheel.spring().incrWheelSpeed(std::min( max_decel * dt, (-_right_wheel.spring().getWheelSpeed()) ) );
    }
}

bool BAAirbus320JSONRigidBody::onAsyncKeyPress(IScreenMouseInfo *scrn, float dt)
{
    IJoystick *joy = _custom_fg.getJoystick();

    double max_decel = 6.0f;
    double max_accel = 6.0f;
    max_decel = 12.0f;

    /////////////TEST CODE///////////////////////
#if defined DANGEROUS_CG_CHANGE
    if( Height() > 100/3.2808 )
    {
        static Vector3D shift(0,0,0);
        shift.z += 0.1 * dt;
        if( shift.z > 4.0 )
            shift.z = 4.0;

        setCG(Vector3D(0,3.34,-1.75)+ shift);
    }
#endif
    //////////////////////////////////////

    if(
        #ifdef ANDROID
            isUsingMouse() &&
        #endif
            joy && joy->isAvailable() )
    {
        float fAileron(0.0f);
        float fPitch(0.0f);
        float fYaw(0.0f);
        float fThrust(0.0f);

        fAileron = joy->joyGetX();
        fPitch = joy->joyGetY();

#ifdef ANDROID
        HeightData hd;
        _custom_fg.getWorld()->getHeightFromPosition(getGPSLocation(), hd);

        fAileron *= 2.0f;
        if( hd.Height() < 5.0)
        	fYaw = fAileron;

        fPitch -= sin( 40/180.0f * M_PI);
        fPitch *= 2.0f;
#else
        fYaw = joy->joyGetZ() * 2.0f;

        fThrust = std::fabs(joy->joyGetV()) > 0.2f ? joy->joyGetV() : 0.0f;
#endif
        setPower(getPower(0) - fThrust);

        _front_wheel.spring().setSteeringAngle(fYaw * 55.0f);
        hydraulics().setDeflection(_vertical_tail.element(0)->controlSurfaceN(0), fYaw * 15.0f );

        hydraulics().setDeflection( _left_wing.element(0)->controlSurfaceN(0), fAileron * 15.0f );
        hydraulics().setDeflection( _right_wing.element(0)->controlSurfaceN(0), -fAileron * 15.0f );

        hydraulics().setDeflection( _left_tail_wing.element(0)->controlSurfaceN(0), -fPitch * 20.0f );
        hydraulics().setDeflection( _right_tail_wing.element(0)->controlSurfaceN(0), -fPitch * 20.0f );

        float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();

#ifdef ANDROID
        if( hd.Height() < 1.5)
        	deflection_l = 0;
        else
#endif
        	deflection_l -= dt * fPitch * 4;

        float MAX_DEFL = 10;
        if( deflection_l < -MAX_DEFL )
            deflection_l = -MAX_DEFL;
        if( deflection_l > MAX_DEFL )
            deflection_l = MAX_DEFL;

        _left_tail_wing.controlSurface0()->setDeflection(deflection_l);
        _right_tail_wing.controlSurface0()->setDeflection(deflection_l);

        if( joy->numberofButtonsPressed())
        {
            int dwWord = joy->buttonFlagPressed();

            //128(down) - 32 (up)
            if( dwWord & 8 || dwWord & 4 )
            {
                float diff = (dwWord&4? 1 : -1) * 0.5f;

                float MAX_DEFL = 15;
                float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();
                if( deflection_l < -MAX_DEFL )	deflection_l = -MAX_DEFL;
                if( deflection_l > MAX_DEFL )	deflection_l = MAX_DEFL;
                hydraulics().setDeflection(_left_tail_wing.controlSurface0(), deflection_l+diff );

                float deflection_r = _right_tail_wing.controlSurface0()->getDeflection();
                if( deflection_r < -MAX_DEFL )	deflection_r = -MAX_DEFL;
                if( deflection_r > MAX_DEFL )	deflection_r  = MAX_DEFL;
                hydraulics().setDeflection( _right_tail_wing.controlSurface0(), deflection_r+diff );
            }

            if( dwWord & 2) //Regular Braking.
                applyBrakes(dt,false);
        }
    }

#ifdef WIN32
    if( simulatorKeyDown(Qt::Key_3) )
    {
        if( !simulatorKeyDown(Qt::Key_Control) )
        {
            float deflection_l = _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
            deflection_l -= dt * 30;
            if( deflection_l < -25 )
                deflection_l = -25;
            _left_tail_wing.element(0)->controlSurfaceN(0)->setDeflection( deflection_l);

            float deflection_r = _right_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
            deflection_r -= dt * 30;
            if( deflection_r < -25 )
                deflection_r = -25;
            _right_tail_wing.element(0)->controlSurfaceN(0)->setDeflection( deflection_r);
        }
        else
        {
            float MAX_DEFL = 10;
            float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();
            deflection_l -= dt * 30;
            if( deflection_l < -MAX_DEFL )
                deflection_l = -MAX_DEFL;
            _left_tail_wing.controlSurface0()->setDeflection( deflection_l);

            float deflection_r = _right_tail_wing.controlSurface0()->getDeflection();
            deflection_r -= dt * 30;
            if( deflection_r < -MAX_DEFL )
                deflection_r = -MAX_DEFL;
            _right_tail_wing.controlSurface0()->setDeflection( deflection_r);
        }
    }

    if( simulatorKeyDown(Qt::Key_4) )
    {
        if( !simulatorKeyDown(Qt::Key_Control) )
        {
            float deflection_l = _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
            deflection_l += dt * 30;
            if( deflection_l > 25 )
                deflection_l = 25;
            _left_tail_wing.element(0)->controlSurfaceN(0)->setDeflection( deflection_l);

            float deflection_r = _right_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
            deflection_r += dt * 30;
            if( deflection_r > 25 )
                deflection_r = 25;
            _right_tail_wing.element(0)->controlSurfaceN(0)->setDeflection( deflection_r);
        }
        else
        {
            float MAX_DEFL = 10;
            float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();
            deflection_l += dt * 30;
            if( deflection_l > MAX_DEFL )
                deflection_l = MAX_DEFL;
            _left_tail_wing.controlSurface0()->setDeflection( deflection_l);

            float deflection_r = _right_tail_wing.controlSurface0()->getDeflection();
            deflection_r += dt * 30;
            if( deflection_r > MAX_DEFL )
                deflection_r = MAX_DEFL;
            _right_tail_wing.controlSurface0()->setDeflection( deflection_r);
        }
    }

    if( simulatorKeyDown(Qt::Key_5) )
    {
        float deflection_l = _left_wing.element(0)->controlSurfaceN(0)->getDeflection();
        deflection_l -= dt * 30;
        if( deflection_l < -25 )
            deflection_l = -25;
        _left_wing.element(0)->controlSurfaceN(0)->setDeflection(deflection_l);

        float deflection_r = _right_wing.element(0)->controlSurfaceN(0)->getDeflection();
        deflection_r += dt * 30;
        if( deflection_r > 25 )
            deflection_r = 25;
        _right_wing.element(0)->controlSurfaceN(0)->setDeflection(deflection_r);
    }

    if( simulatorKeyDown(Qt::Key_6) )
    {
        float deflection_l = _left_wing.element(0)->controlSurfaceN(0)->getDeflection();
        deflection_l += dt * 30;
        if( deflection_l > 25 )
            deflection_l = 25;
        _left_wing.element(0)->controlSurfaceN(0)->setDeflection(deflection_l);

        float deflection_r = _right_wing.element(0)->controlSurfaceN(0)->getDeflection();
        deflection_r -= dt * 30;
        if( deflection_r < -25 )
            deflection_r = -25;
        _right_wing.element(0)->controlSurfaceN(0)->setDeflection(deflection_r);
    }

    if( simulatorKeyDown(Qt::Key_7) )
    {
        _front_wheel.spring().incrSteeringAngle( -dt*30 );
        float deflection = _front_wheel.spring().getSteeringAngle() ;
        if( deflection < -25 )	deflection = -25;
        if( deflection > 25 )	deflection = 25;
        _vertical_tail.element(0)->controlSurfaceN(0)->setDeflection(deflection);

    }

    if( simulatorKeyDown(Qt::Key_8) )
    {
        _front_wheel.spring().incrSteeringAngle( dt*30 );
        float deflection = _front_wheel.spring().getSteeringAngle() ;
        if( deflection < -25 )	deflection = -25;
        if( deflection > 25 )	deflection = 25;
        _vertical_tail.element(0)->controlSurfaceN(0)->setDeflection(deflection);
    }

    if( simulatorKeyDown(Qt::Key_0) )
    {
        _front_wheel.spring().setSteeringAngle(0.0f);

        hydraulics().setDeflection( _left_wing.element(0)->controlSurfaceN(0), 0.0f );
        hydraulics().setDeflection( _right_wing.element(0)->controlSurfaceN(0), 0.0f );
        hydraulics().setDeflection( _left_tail_wing.element(0)->controlSurfaceN(0), 0.0f );
        hydraulics().setDeflection( _right_tail_wing.element(0)->controlSurfaceN(0), 0.0f );
        hydraulics().setDeflection( _vertical_tail.element(0)->controlSurfaceN(0), 0.0f );
        hydraulics().setDeflection( _left_tail_wing.controlSurface0(), 0.0f );
        hydraulics().setDeflection( _right_tail_wing.controlSurface0(), 0.0f );
    }

    if( simulatorKeyDown(Qt::Key_9) )
    {
        _front_wheel.spring().setWheelSpeed(-std::min(fabs(_front_wheel.spring().getWheelSpeed()-max_accel* dt),100.0));
        _left_wheel.spring().setWheelSpeed(-std::min(fabs(_left_wheel.spring().getWheelSpeed()-max_accel* dt),100.0));
        _right_wheel.spring().setWheelSpeed(-std::min(fabs(_right_wheel.spring().getWheelSpeed()-max_accel* dt),100.0));
    }

    if( simulatorKeyDown(Qt::Key_PageDown) )
        setPower(getPower(0) - dt * 20);

    if( simulatorKeyDown(Qt::Key_PageUp) )
        setPower(getPower(0) + dt * 20);

    if( simulatorKeyDown(Qt::Key_B) )
        applyBrakes(dt, simulatorKeyDown(Qt::Key_Shift));

    if( isUsingMouse() )
    {
        //IMouse* mouse = InputHandler::getMouse();

        int x, y;
        scrn->GetMousePos(x, y);

        int width, height;
        scrn->GetScreenDims(width, height);

        int mx = width /2 ;
        int my = height /2 ;

        float dx = (x - mx) / 20.0f;
        float dy = (y - my) / 20.0f;

        if( dx < -25 ) dx = -25;
        if( dx > 25 ) dx = 25;
        if( dy < -35 ) dy = -35;
        if( dy > 35 ) dy = 35;

        //hydraulics().setDeflection( _left_wing.element(0)->controlSurfaceN(2), 0);
        //hydraulics().setDeflection( _right_wing.element(0)->controlSurfaceN(2), 0);

        if( Height() < 2.0f )
        {
            hydraulics().setDeflection( _left_wing.element(0)->controlSurfaceN(0), dx/8.0f );
            hydraulics().setDeflection( _right_wing.element(0)->controlSurfaceN(0), -dx/8.0f );
        }
        else
        {
            hydraulics().setDeflection( _left_wing.element(0)->controlSurfaceN(0), dx );
            hydraulics().setDeflection( _right_wing.element(0)->controlSurfaceN(0), -dx );

            /*if( velocity().Magnitude() < 180 )
            {
                if( dx < -10 )
                    hydraulics().setDeflection( _left_wing.element(0)->controlSurfaceN(2), (dx+10)/4.0f);

                if( dx > 10 )
                    hydraulics().setDeflection( _right_wing.element(0)->controlSurfaceN(2), -(dx+10)/4.0f);
            }*/
        }

        hydraulics().setDeflection( _left_tail_wing.element(0)->controlSurfaceN(0), -dy );
        hydraulics().setDeflection( _right_tail_wing.element(0)->controlSurfaceN(0), -dy );

        const float stabiliser = _left_tail_wing.controlSurface0()->getDeflection();
        const float deflection_l = std::clamp(stabiliser - dt * dy / 20.0f, -10.0f, 10.0f);

        _left_tail_wing.controlSurface0()->setDeflection(deflection_l);
        _right_tail_wing.controlSurface0()->setDeflection(deflection_l);



        dx = (x - mx) / 10.0f /2.0f;

        _front_wheel.spring().setSteeringAngle(dx);

        dx /= 2.0f *4.0f;

        if( dx < -25 ) dx = -25;
        if( dx > 25 ) dx = 25;

        hydraulics().setDeflection( _vertical_tail.element(0)->controlSurfaceN(0), dx );
    }
#endif


    if( _front_wheel.spring().getSteeringAngle() < -75 )	_front_wheel.spring().setSteeringAngle( -75);
    if( _front_wheel.spring().getSteeringAngle() > 75 )	_front_wheel.spring().setSteeringAngle(75);

    return true;
}

void BAAirbus320JSONRigidBody::readRollPitchCommands(float& roll, float& pitch)
{
    roll = hydraulics().getDeflection(_left_wing.element(0)->controlSurfaceN(0));
    pitch = hydraulics().getDeflection(_left_tail_wing.element(0)->controlSurfaceN(0));
}

void BAAirbus320JSONRigidBody::updateCameraView()
{
    JSONRigidBody::updateCameraView();
    CameraView* view = getCameraProvider()->getCameraView();

    switch((ViewPosition)getCameraProvider()->curViewIdx())
    {
    case CockpitForwards :
        view->setPosition(toNonLocalTranslateFrame(Vector3D(-0.45, 4.80, -15.0)));
        break;
    case PassengerLeftMiddle :
    {
        QuarternionD q = MathSupport<double>::MakeQHeading(90);
        Vector3D e = -MathSupport<double>::MakeEuler(getGroundOrientation() * q);
        view->setPosition(toNonLocalTranslateFrame(Vector3D(1.7, 4.5, 3.4)));
        view->setOrientation(e.toFloat());
        view->setDescription("LeftSeat");
    }
        break;
    case RightGearWheel :
        break;
    }
}

void BAAirbus320JSONRigidBody::airResetPos()
{
    reset();
    initSpeedAndPos();
}

void BAAirbus320JSONRigidBody::airResetApproachPos()
{
    double fMilesOut = 3.5f;
    airResetApproachPos(GPSLocation(51.4648,-0.4719087,fMilesOut * 350/3.2808)
        + Vector3D(-fMilesOut * 5280 / 3.2808f, 0, rand()%500-250), 90);
}

void BAAirbus320JSONRigidBody::airResetApproachPos(const GPSLocation& position, float heading, double descentDegrees)
{
    reset();
    setPosition(position);
    setEuler(0, heading, 0);
    double dSpeed = 160 * 1.15f * 1.609334f / 3600 * 1000 ;
    const double slope = DegreesToRadians(descentDegrees);
    setVelocity(toNonLocalFrame(Vector3D(0, -dSpeed * std::sin(slope), -dSpeed * std::cos(slope))));
    setAngularVelocity( 0, 0, 0 );
}

void BAAirbus320JSONRigidBody::airSpoilerToggle(bool bLeft)
{
    if( bLeft)
    {
        AeroControlSurface *pML = _left_wing.element(0)->controlSurfaceN(2);
        AeroControlSurface *pInnerML = _left_wing.element(1)->controlSurfaceN(1);

        if( hydraulics().getDeflection( pML ) == 0 )
        {
            hydraulics().setDeflection( pML, -50.0f );
            hydraulics().setDeflection( pInnerML, -50.0f );
        }
        else
        {
            hydraulics().setDeflection( pML, 0.0f );
            hydraulics().setDeflection( pInnerML, 0.0f );
        }
    }
    else
    {
        AeroControlSurface *pMR = _right_wing.element(0)->controlSurfaceN(2);
        AeroControlSurface *pInnerML = _right_wing.element(1)->controlSurfaceN(1);

        if( hydraulics().getDeflection( pMR ) == 0 )
        {
            hydraulics().setDeflection( pMR, -50.0f );
            hydraulics().setDeflection( pInnerML, -50.0f );
        }
        else
        {
            hydraulics().setDeflection( pMR, 0.0f );
            hydraulics().setDeflection( pInnerML, 0.0f );
        }
    }
}

void BAAirbus320JSONRigidBody::airFlapIncr(int incr)
{
    if (getState() == STATE::PLAYBACK)
        return;

    const int previous = _highLift.lever;
    const int selected = std::clamp(previous + incr, 0, 4);
    if (selected == previous)
        return;

    _highLift.lever = selected;
    if (selected == 1)
    {
        const double speed = highLiftAirspeed();
        const bool withFlaps = speed < 210.0 && (previous >= 2 || mainGearOnGround() || speed <= 100.0);
        _highLift.configuration = static_cast<int>(withFlaps ? Config::OnePlusF : Config::One);
    }
    else
        _highLift.configuration = selected == 0 ? 0 : selected + 1;
    _highLift.available = 1;
}

void BAAirbus320JSONRigidBody::applyBrakes(bool bApply)
{
    if( bApply)
    {
        _left_wheel.spring().setDrivingState( SpringModel::DrivingState::BRAKE );
        _right_wheel.spring().setDrivingState( SpringModel::DrivingState::BRAKE );
    }
    else
    {
        _left_wheel.spring().setDrivingState( SpringModel::DrivingState::NEUTRAL );
        _right_wheel.spring().setDrivingState( SpringModel::DrivingState::NEUTRAL );
    }
}

bool BAAirbus320JSONRigidBody::onSyncKeyPress()
{
    return false;
}

void BAAirbus320JSONRigidBody::initSpeedAndPos()
{
    double deg = 5+20;
    double deg2 = 0;
    double ang = DegreesToRadians(deg2);
    double speed = 70.0f/5;

    setVelocity( -speed*sin(ang), 0, -speed*cos(ang) );
    setPosition( 0, 120, 40 );

    setPosition( GPSLocation() );
    setEuler( 0, deg, 0 );

    setVelocity(0,0,0);
    setAngularVelocity( 0, 0, 0 );

    setPosition(GPSLocation(51.4648,-0.4719087,22));
    setVelocity(0,0,0);
    setEuler( 5,270,-0.1);

    if (_airport == Airport::LXGB)
    {
        setEuler(0, 270, 0);
        setPosition( GPSLocation(36.151473, -5.339665,5));
    }
    else
    {
        setPosition( GPSLocation(51.464951, -0.434115,22));
    }
}

void BAAirbus320JSONRigidBody::orderForceGroup(std::vector<GSForceGenerator*>& group)
{
    // Both main wings and both tails run at 15 Hz. The default group order
    // derives from pointer order, so explicitly run the wake sources first.
    std::stable_partition(group.begin(), group.end(), [this](const auto* generator) {
        return generator == &_left_wing || generator == &_right_wing;
    });
}

void BAAirbus320JSONRigidBody::addForceGenerators()
{
    std::string path = getPath();

    if( !_wingAoaData.load( path + "a320.afl" ) )
        std::cout << "Failed to load WingData : a320.afl";

    if( !_rudderAoaData.load( path + "NACA 0009 (symmetrical).afl" ) )
        std::cout << "Failed to load NACA 0009 (symmetrical).afl : NACA 0009 (symmetrical)";

    if( !_elevatorAoaData.load( path + "NACA 0009 (symmetrical).afl" ) )
        std::cout << "Failed to load NACA 0009 (symmetrical).afl : NACA 0009 (symmetrical)";

    addForceGenerator( "gravityFG", &_gravityFG, 15 );

    addForceGenerator( "vertical_tail", &_vertical_tail, 15 );

    addForceGenerator( "left_wing", &_left_wing, 15 );
    addForceGenerator( "right_wing", &_right_wing, 15 );

    _left_tail_wing.setInducedAirflow([this] {
        return _left_wing.isActive(this) ? _left_wing.wake() : Vector3D();
    });
    _right_tail_wing.setInducedAirflow([this] {
        return _right_wing.isActive(this) ? _right_wing.wake() : Vector3D();
    });
    addForceGenerator( "left_tail_wing", &_left_tail_wing, 15 );
    addForceGenerator( "right_tail_wing", &_right_tail_wing, 15 );

    addForceGenerator( "left_engine", &_left_engine, 15 );
    addForceGenerator( "right_engine", &_right_engine, 15 );


    int fps = 150;

    addForceGenerator( "custom_fg", &_custom_fg );

    addForceGenerator( "left_engine_under_pod", &_left_engine_under_pod, fps );
    addForceGenerator( "right_engine_under_pod", &_right_engine_under_pod, fps );

    addForceGenerator( "left_wing_horiz", &_left_wing_horiz,fps );
    addForceGenerator( "right_wing_horiz", &_right_wing_horiz,fps );

    addForceGenerator( "left_tail_horiz", &_left_tail_horiz,fps );
    addForceGenerator( "right_tail_horiz", &_right_tail_horiz,fps );

    addForceGenerator( "above_nose", &_above_nose,fps);
    addForceGenerator( "front_nose", &_front_nose,fps);
    addForceGenerator( "rear_body", &_rear_body,fps);
    addForceGenerator( "above_vtail", &_above_vtail,fps);
    addForceGenerator( "lower_rear_body", &_lower_rear_body, fps );

    addForceGenerator( "front_wheel", &_front_wheel, fps );
    addForceGenerator( "left_wheel", &_left_wheel, fps );
    addForceGenerator( "right_wheel", &_right_wheel, fps );

    //MOJ_JEB
    //WheelConstrainedSpring<0,BAAirbus320JSONRigidBody>::Attach( this, fps);

    JSONRigidBodyBuilder body(this);

    try
    {
        body.build(path + "BAAirbusA320.body");

        // Distribute the whole-aircraft incremental target across the existing wing
        // panels, retaining the original section polar at zero flap. The solver's
        // induced-drag term continues to use the corrected local lift.
        const auto flapWeight = [](double span) {
            // Retain a slat contribution outboard, with more incremental lift
            // carried by flap-covered panels nearer the fuselage.
            return 1.35 - 0.7 * std::clamp(std::abs(span) / 17.16, 0.0, 1.0);
        };
        double projectedArea = 0.0, weightedArea = 0.0;
        for (auto* wing : {&_left_wing, &_right_wing})
            for (size_t i = 0; i < wing->size(); ++i)
                for (size_t j = 0; j < wing->element(i)->size(); ++j)
                {
                    const auto* panel = wing->element(i)->element(j);
                    const double projection = panel->getArea() * std::abs(panel->getNormal().y);
                    projectedArea += projection;
                    weightedArea += projection * flapWeight(panel->getContactPoint().x);
                }

        constexpr double referenceArea = 122.4;
        const double areaScale = referenceArea / std::max(1.0, weightedArea);
        const double profileScale = referenceArea / std::max(1.0, projectedArea);
        for (auto* wing : {&_left_wing, &_right_wing})
        {
            auto* outer = wing->element(0)->controlSurfaceN(1);
            auto* inner = wing->element(1)->controlSurfaceN(0);
            for (auto* flap : {outer, inner})
                flap->useExternalFlapAerodynamics();
            const double finiteWing = std::max(1.0, M_PI * wing->getAspectRatio() * wing->element(0)->getEfficiency());
            wing->setSectionCorrection([this, areaScale, profileScale, flapWeight, finiteWing]
                (double aoa, double span, double& cl, double& cd, double&) {
                using namespace A320HighLiftReference;
                const double progress = aerodynamicProgress(_highLift);
                if (progress <= 0.0)
                    return;
                const auto clean = evaluate(0.0, aoa);
                const auto highLift = evaluate(progress, aoa);
                const auto lower = static_cast<size_t>(progress);
                const auto upper = std::min(lower + 1, configurations.size() - 1);
                const double profile = interpolate(configurations[lower].cd0, configurations[upper].cd0, progress - lower);
                double cleanSection = 0.0, unusedCd = 0.0, unusedCm = 0.0;
                _wingAoaData.ClCdCm(aoa, cleanSection, unusedCd, unusedCm);
                const double nominalWing = cleanSection / (1.0 + std::abs(cleanSection) / finiteWing);
                const double cleanMismatch = clean.cl - nominalWing / profileScale;
                const double targetIncrement = highLift.cl - clean.cl + smooth(progress / 2.0) * cleanMismatch;
                cl += areaScale * flapWeight(span) * targetIncrement;
                cd += profileScale * (profile - configurations.front().cd0);
            });
        }

        float fResponseRate = 80.0f;
        hydraulics().setResponseRate( _vertical_tail.element(0)->controlSurfaceN(0), fResponseRate );

        hydraulics().setResponseRate( _left_wing.element(0)->controlSurfaceN(0), fResponseRate);
        hydraulics().setResponseRate( _left_wing.element(0)->controlSurfaceN(2), 40 );
        hydraulics().setResponseRate( _left_wing.element(1)->controlSurfaceN(1), 80 );

        hydraulics().setResponseRate( _right_wing.element(0)->controlSurfaceN(0), fResponseRate );
        hydraulics().setResponseRate( _right_wing.element(0)->controlSurfaceN(2), 40 );
        hydraulics().setResponseRate( _right_wing.element(1)->controlSurfaceN(1), 80 );

        hydraulics().setResponseRate( _left_tail_wing.controlSurface0(), 1.0f );
        hydraulics().setResponseRate( _left_tail_wing.element(0)->controlSurfaceN(0), fResponseRate );

        hydraulics().setResponseRate( _right_tail_wing.controlSurface0(), 1.0f );
        hydraulics().setResponseRate( _right_tail_wing.element(0)->controlSurfaceN(0), fResponseRate );

    }
    catch( const std::string& str )
    {
        std::cout << str << " : JSON config parse failed";
    }
}

float BAAirbus320JSONRigidBody::airGetAileron() const
{
	return _left_wing.element(0)->controlSurfaceN(0)->getDeflection();
}

float BAAirbus320JSONRigidBody::airGetPitch() const
{
	return _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
}


/////////////////////////////////////////////////////////////////////////////////////////////////

