#include "stdafx.h"
#include "PhysicsKernel.h"
#include <algorithm>
#include <array>
#include <cmath>
#include "AirProperties.h"
#include "QtKeyState.h"
#include "SimulatorShortcuts.h"
#include "BA320RigidBody.h"
#include "AircraftHighLift.h"
#include "JSONRigidBodyBuilder.h"
#include "A320HighLiftReference.h"
#include "A320CleanAerodynamics.h"
#include "A320HighLiftAerodynamics.h"
#include "A320TrimSolver.h"
#include "AerodynamicPanelMath.h"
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
constexpr float stabiliserLimit = 10.0f;
constexpr float stabiliserRate = 1.0f; // degrees per second
constexpr float elevatorRate = 80.0f;
constexpr float elevatorLimit = 35.0f;
constexpr float mouseAileronLimit = 25.0f;
// OpenAP A320 gear-down drag increment, referenced to the aircraft wing area.
constexpr double landingGearDeltaCd = 0.017;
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


BAAirbus320JSONRigidBody::BAAirbus320JSONRigidBody(std::string name) :
    TrackerAirbusRigidBody(name, TrackerAircraftExterior::Type::A320),
    //_windTunnel(_left_wing,_right_wing),
    _vertical_tail(&_rudderAoaData),
    _left_wing(&_wingAoaData,true),
    _right_wing(&_wingAoaData, true),
    _left_tail_wing(&_elevatorAoaData),
    _right_tail_wing(&_elevatorAoaData)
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
    _front_wheel.spring().configureAircraftWheel({26, 0.72, 0.014, 0, 0, false});
    for (auto* gear : {&_left_wheel, &_right_wheel})
        gear->spring().configureAircraftWheel({48, 0.72, 0.014, 1.15, 0, true});
    configureLandingGearDrag(landingGearDragCoefficient());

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

double BAAirbus320JSONRigidBody::landingGearDragCoefficient()
{
    return landingGearDeltaCd;
}

void BAAirbus320JSONRigidBody::configureLandingGearDrag(double deltaCd)
{
    const std::array wheels{&_front_wheel, &_left_wheel, &_right_wheel};
    std::array<double, 3> frontalWeights{};
    double totalWeight = 0.0;
    for (std::size_t i = 0; i < wheels.size(); ++i)
    {
        // Similar gear assemblies with twin wheels. Radius squared is a
        // relative frontal-area proxy for allocating the aircraft-level drag.
        const double radius = wheels[i]->spring().getWheelRadius();
        frontalWeights[i] = radius * radius;
        totalWeight += frontalWeights[i];
    }
    const double dragArea = A320HighLiftReference::referenceAreaM2 * deltaCd;
    for (std::size_t i = 0; i < wheels.size(); ++i)
        wheels[i]->setExtendedDragArea(dragArea * frontalWeights[i] / totalWeight, static_cast<int>(i));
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
    pose.aileronLeft = _left_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.aileronRight = _right_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.elevatorLeft = _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.elevatorRight = _right_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.stabiliserLeft = _left_tail_wing.controlSurface0()->getDeflection();
    pose.stabiliserRight = _right_tail_wing.controlSurface0()->getDeflection();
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
    const auto relativeAir = relativeAirflow(_custom_fg.getWeather(), cg());
    sample.simulationSeconds = _diagnosticSimulationSeconds + dt;
    sample.altitude = Height();
    sample.density = AirProperties::Density(sample.altitude);
    sample.tas = relativeAir.Magnitude();
    constexpr double metresPerSecondPerKnot = 0.514444;
    sample.ias = AirProperties::Airspeed(sample.tas / metresPerSecondPerKnot, sample.altitude, 0) * metresPerSecondPerKnot;
    const auto ground = QVRotate(~getQGps(), velocity());
    sample.groundSpeed = std::hypot(ground.x, ground.z);
    sample.flightPathDeg = RadiansToDegrees(std::atan2(ground.y, sample.groundSpeed));
    sample.verticalSpeedMps = ground.y;
    const auto& attitude = getEuler();
    sample.attitudeDeg = {-attitude.x, attitude.z, attitude.y};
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
    sample.elevatorCommand = _elevatorCommand;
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
    updatePitchControls(dt);
    updateSpoilerScheduling(dt,_custom_fg.getWeather(),_highLift.configuration==4 || _highLift.flap>15,
                            _highLift.configuration==5 || _highLift.flap>20);
}

void BAAirbus320JSONRigidBody::clearManualPitchInput()
{
    _elevatorCommand = 0.0f;
    _trimInput = 0;
    _trimReset = false;
    _automaticTrimTarget.reset();
    if (getState() == STATE::PLAYBACK)
        _pitchGeometryDirty = true;
}

void BAAirbus320JSONRigidBody::updatePitchControls(double dt)
{
    if (getState() == STATE::PLAYBACK || !std::isfinite(dt) || dt <= 0.0)
        return;

    const auto step = static_cast<float>(dt);
    auto* stabiliser = _left_tail_wing.controlSurface0();
    auto* elevator = _left_tail_wing.element(0)->controlSurfaceN(0);
    const float actualTrim = stabiliser->getDeflection();
    // Force-only calibration probes confirm positive THS deflection is nose-down.
    const float manualTrim = std::clamp(_trimReset
        ? advanceHighLiftSurface(actualTrim, 0.0f, stabiliserRate * step)
        : actualTrim + _trimInput * stabiliserRate * step, -stabiliserLimit, stabiliserLimit);
    const float trim = _trimInput || _trimReset ? manualTrim : _automaticTrimTarget.value_or(manualTrim);
    _automaticTrimTarget.reset();
    const bool manualOwnsTrim=(_trimInput || _trimReset) && normalFlightControl() &&
                              flightControlSettings().automaticTrim;
    const float pitch = advanceHighLiftSurface(elevator->getDeflection(), _elevatorCommand, elevatorRate * step);
    if (trim == 0.0f)
        _trimReset = false;

    for (auto* tail : {&_left_tail_wing, &_right_tail_wing})
    {
        auto* trimSurface = tail->controlSurface0();
        auto* elevatorSurface = tail->element(0)->controlSurfaceN(0);
        if (manualOwnsTrim)
            hydraulics().clearDeflection(trimSurface);
        if (_pitchGeometryDirty || trimSurface->getDeflection() != trim)
            trimSurface->setDeflection(trim);
        if (_pitchGeometryDirty || elevatorSurface->getDeflection() != pitch)
            elevatorSurface->setDeflection(pitch);
    }
    _pitchGeometryDirty = false;
}

void BAAirbus320JSONRigidBody::selectAeroStudy(AeroStudy study)
{
    TrackerAirbusRigidBody::selectAeroStudy(study);
    _left_wing.incidenceStudyDeg=_right_wing.incidenceStudyDeg=
        study==AeroStudy::WingMinusTwo || study==AeroStudy::Combined ? -2. : 0.;
}

void BAAirbus320JSONRigidBody::reset()
{
    _parkingBrake = false;
    _diagnosticRequested = false;
    _diagnosticReady = false;
    TrackerAirbusRigidBody::reset();
    selectAeroStudy(AeroStudy::Original);
    resetSpoilers();
    _landingGear.reset();
    _highLift = {};
    updateHighLift(0.0);
    clearManualPitchInput();
    for (auto* tail : {&_left_tail_wing, &_right_tail_wing})
    {
        tail->controlSurface0()->setDeflection(0.0f);
        tail->element(0)->controlSurfaceN(0)->setDeflection(0.0f);
    }
}

AirbusSpoilers::MainContact BAAirbus320JSONRigidBody::spoilerMainContact()
{
    if (!_landingGear.state(false).downLocked())
        return {};
    return {_left_wheel.spring().isGroundContact(),_right_wheel.spring().isGroundContact()};
}

TrackerAirbusRigidBody::FlightControlSurfaces BAAirbus320JSONRigidBody::controlledSurfaces()
{
    return {_left_tail_wing.element(0)->controlSurfaceN(0),_right_tail_wing.element(0)->controlSurfaceN(0),
            _left_wing.element(0)->controlSurfaceN(0),_right_wing.element(0)->controlSurfaceN(0),
            _vertical_tail.element(0)->controlSurfaceN(0),_left_tail_wing.controlSurface0(),_right_tail_wing.controlSurface0()};
}

void BAAirbus320JSONRigidBody::setAutomaticStabiliser(const FlightControlSurfaces& surfaces,float left,float)
{
    // Force-only calibration can leave a hydraulic target for the same
    // surfaces. The A320's native pitch actuator owns them after handover.
    hydraulics().clearDeflection(surfaces.stabiliser);
    hydraulics().clearDeflection(surfaces.stabiliserR);
    _automaticTrimTarget=left;
}

TrackerAirbusRigidBody::FlightControlConfiguration BAAirbus320JSONRigidBody::controlConfiguration()
{
    return {_highLift.lever,_highLift.configuration,_highLift.flap,_highLift.slat,
            _landingGear.state(false).downLocked() && _front_wheel.spring().isGroundContact()};
}

void BAAirbus320JSONRigidBody::setControlledElevator(const FlightControlSurfaces&,float target)
{
    _elevatorCommand=target;
}

bool BAAirbus320JSONRigidBody::mainGearOnGround()
{
    return _landingGear.state(false).downLocked()
        && (_left_wheel.spring().isGroundContact() || _right_wheel.spring().isGroundContact());
}

double BAAirbus320JSONRigidBody::highLiftAirspeed()
{
    const auto velocity = relativeAirflow(_custom_fg.getWeather(), cg());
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

bool BAAirbus320JSONRigidBody::initialiseTrimState(const A320TrimCondition& c, const A320TrimPoint& point,
                                                 GPSLocation position, double heading)
{
    if (getState() != STATE::NORMAL || !(c.massKg > 0) || !(c.tasMps > 0) ||
        !std::isfinite(c.massKg) || !std::isfinite(c.tasMps) || !std::isfinite(c.flightPathDeg) ||
        !std::isfinite(point.pitchDeg) || !std::isfinite(point.trimDeg) || !std::isfinite(point.elevatorDeg) ||
        !std::isfinite(point.throttlePercent) || !std::isfinite(heading) ||
        c.configuration < 0 || c.configuration >= static_cast<int>(A320HighLiftReference::configurations.size()))
        return false;
    HeightData clearance;
    auto* world = _custom_fg.getWorld();
    if (!world || !world->getHeightFromPosition(position, clearance) || !(clearance.Height() > 30))
        return false;

    if(PhysicsMath::active()!=PhysicsMath::Backend::Legacy &&
       !PhysicsMath::invert(PhysicsMath::toGL(static_cast<JSONRigidBody&>(*this).physicalInertia().toDouble())).ok()){
        qWarning("Trim reset rejected invalid authored inertia");
        return false;
    }
    reset();
    // BIN replay can leave its recorded CG in the live body. Apply the
    // same authored CG and inertia as the isolated calibration aircraft.
    static_cast<JSONRigidBody&>(*this).initialiseGeometry();
    setWorldFrame();
    setForce({});
    setTorque({});
    setMass(c.massKg);
    setPosition(position);
    const auto wind = world->getWeather()->windVelocityWorld(position.position());
    heading = Atmosphere::crabHeading(position, heading, c.tasMps*std::cos(DegreesToRadians(c.flightPathDeg)), wind);
    const auto localHeading = MathSupport<double>::MakeQHeading(heading);
    setOrientation(position.makeQOrientation() * localHeading * MathSupport<double>::MakeQ(point.pitchDeg, 0, 0));
    const double gamma = DegreesToRadians(c.flightPathDeg);
    const auto air = QVRotate(localHeading, Vector3D(0, c.tasMps * std::sin(gamma), -c.tasMps * std::cos(gamma)));
    setVelocity(QVRotate(getQGps(), air) + wind);
    setAngularVelocity(0, 0, 0);
    GSRigidBody::update(0.0);

    // The clearance check precedes the reset, and the normal airborne
    // retraction interlock is retained.
    if (!c.gearDown && !_landingGear.toggle(*this))
        return false;
    _landingGear.update(AircraftLandingGear::travelSeconds);
    _highLift = {A320HighLiftReference::configurations[c.configuration].lever, c.configuration,
        static_cast<float>(c.flapDeg), static_cast<float>(c.slatDeg), 1};
    updateHighLift(0.0);

    const auto neutral = [this](AeroControlSurface* surface) {
        hydraulics().setDeflection(surface, 0);
        if (surface->getDeflection() != 0)
            surface->setDeflection(0);
    };
    for (auto* wing : {&_left_wing, &_right_wing})
    {
        neutral(wing->element(0)->controlSurfaceN(0));
        neutral(wing->element(0)->controlSurfaceN(2));
        neutral(wing->element(1)->controlSurfaceN(1));
    }
    neutral(_vertical_tail.element(0)->controlSurfaceN(0));
    // Neutralise any panel normals last written by the live control actuators.
    // Match the builder's neutral aerodynamic planes used by the trim aircraft.
    for (auto* surface : {static_cast<AeroForceGenerator*>(&_left_wing),
                          static_cast<AeroForceGenerator*>(&_right_wing), &_vertical_tail})
        for (std::size_t s = 0; s < surface->size(); ++s)
            for (std::size_t e = 0; e < surface->element(s)->size(); ++e)
            {
                auto* strip = surface->element(s)->element(e);
                for (std::size_t p = 0; p < strip->size(); ++p)
                {
                    auto* panel = strip->element(p);
                    Vector3F vertices[4];
                    panel->getBoundaryT(vertices);
                    panel->setNormal(AerodynamicPanelMath::quadNormal(vertices));
                }
            }
    _front_wheel.spring().setSteeringAngle(0);
    _elevatorCommand = static_cast<float>(point.elevatorDeg);
    for (auto* tail : {&_left_tail_wing, &_right_tail_wing})
    {
        tail->controlSurface0()->setDeflection(static_cast<float>(point.trimDeg));
        tail->element(0)->controlSurfaceN(0)->setDeflection(_elevatorCommand);
    }
    _pitchGeometryDirty = false;
    setPower(static_cast<float>(point.throttlePercent));
    _left_engine.initialiseFlightSpools(*this);
    _right_engine.initialiseFlightSpools(*this);
    onForceGeneratorCheckActive();
    return true;
}

void BAAirbus320JSONRigidBody::applyPower(float value)
{
    if (std::isfinite(value) && getState() != STATE::PLAYBACK)
    {
        _left_engine._thrust_percent = std::clamp(value, 0.0f, 100.0f);
        _right_engine._thrust_percent = _left_engine._thrust_percent;
    }
}



bool BAAirbus320JSONRigidBody::onAsyncKeyPress(IScreenMouseInfo *scrn, float dt)
{
    IJoystick *joy = _custom_fg.getJoystick();
    const bool normal=normalFlightControl();
    AirbusFBW::Pilot pilot;
    const auto directTarget=[&](AeroControlSurface* surface,float angle,float tolerance=Hydraulics::defaultTolerance) {
        if (!normal)
            hydraulics().setDeflection(surface,angle,tolerance);
    };
    float elevatorCommand = 0.0f;
    int joystickTrim = 0;

    double brake = _parkingBrake ? 1.0 : 0.0;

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
        setSpoilerRollInputRange(15);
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
        if (fThrust!=0) setPower(getPower(0) - fThrust);

        pilot.raw=pilot.processed={fPitch,fAileron,fYaw};
        _front_wheel.spring().setSteeringAngle(fYaw * 55.0f);
        directTarget(_vertical_tail.element(0)->controlSurfaceN(0), fYaw * 15.0f );

        directTarget( _left_wing.element(0)->controlSurfaceN(0), fAileron * 15.0f );
        directTarget( _right_wing.element(0)->controlSurfaceN(0), -fAileron * 15.0f );

        elevatorCommand = -fPitch * 20.0f;

        if (joy->numberofButtonsPressed())
        {
            const int dwWord = joy->buttonFlagPressed();
            joystickTrim = static_cast<int>((dwWord & 4) != 0) - static_cast<int>((dwWord & 8) != 0);
            if( dwWord & 2) //Regular Braking.
                brake = std::max(brake, 0.45);
        }
    }

#ifdef WIN32
    const bool control = simulatorKeyDown(Qt::Key_Control);
    const int direction = static_cast<int>(simulatorKeyDown(SimulatorShortcuts::a320TrimUp))
        - static_cast<int>(simulatorKeyDown(SimulatorShortcuts::a320TrimDown));
    const bool resetTrim = control && simulatorKeyDown(SimulatorShortcuts::a320TrimNeutral);

    if( !normal && simulatorKeyDown(Qt::Key_5) )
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

    if( !normal && simulatorKeyDown(Qt::Key_6) )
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
        float deflection = _front_wheel.spring().aircraftSteeringRequest() ;
        if( deflection < -25 )	deflection = -25;
        if( deflection > 25 )	deflection = 25;
        if (!normal)
            _vertical_tail.element(0)->controlSurfaceN(0)->setDeflection(deflection);

    }

    if( simulatorKeyDown(Qt::Key_8) )
    {
        _front_wheel.spring().incrSteeringAngle( dt*30 );
        float deflection = _front_wheel.spring().aircraftSteeringRequest() ;
        if( deflection < -25 )	deflection = -25;
        if( deflection > 25 )	deflection = 25;
        if (!normal)
            _vertical_tail.element(0)->controlSurfaceN(0)->setDeflection(deflection);
    }

    if (!control && simulatorKeyDown(SimulatorShortcuts::a320TrimNeutral))
    {
        _front_wheel.spring().setSteeringAngle(0.0f);

        directTarget( _left_wing.element(0)->controlSurfaceN(0), 0.0f );
        directTarget( _right_wing.element(0)->controlSurfaceN(0), 0.0f );
        directTarget( _vertical_tail.element(0)->controlSurfaceN(0), 0.0f );
    }



    if( simulatorKeyDown(Qt::Key_PageDown) )
        setPower(getPower(0) - dt * 20);

    if( simulatorKeyDown(Qt::Key_PageUp) )
        setPower(getPower(0) + dt * 20);

    if( simulatorKeyDown(Qt::Key_B) )
        brake = std::max(brake, simulatorKeyDown(Qt::Key_Shift) ? 1.0 : 0.45);
    _left_wheel.spring().setAircraftBrake(brake);
    _right_wheel.spring().setAircraftBrake(brake);

    if( isUsingMouse() )
    {
        const auto& input = scrn->mouseFlightInput();
        pilot.raw={input.normalised.pitch,input.normalised.roll,0};
        pilot.processed=input.suppressed ? AirbusFBW::Axes{} :
            AirbusFBW::Axes{input.processed.pitch,input.processed.roll,0};
        const float aileron = static_cast<float>(input.processed.roll * mouseAileronLimit);
        setSpoilerRollInputRange(mouseAileronLimit);
        const float pitch = static_cast<float>(input.processed.pitch * elevatorLimit);
        directTarget(_left_wing.element(0)->controlSurfaceN(0), aileron, 0.0f);
        directTarget(_right_wing.element(0)->controlSurfaceN(0), -aileron, 0.0f);
        elevatorCommand = pitch;

        // Retain the aircraft's existing mouse steering and rudder mapping.
        int x, y, width, height;
        scrn->GetMousePos(x, y);
        scrn->GetScreenDims(width, height);
        const float steering = input.suppressed ? 0.0f : (x - width / 2) / 20.0f;
        _front_wheel.spring().setSteeringAngle(steering);
        directTarget(_vertical_tail.element(0)->controlSurfaceN(0),
            std::clamp(steering / 8.0f, -25.0f, 25.0f));
    }
    if (!control && direction != 0)
        elevatorCommand = direction * 25.0f;
    if (!control && simulatorKeyDown(SimulatorShortcuts::a320TrimNeutral))
        elevatorCommand = 0.0f;

    if (resetTrim)
        _trimReset = true;
    _trimInput = resetTrim ? 0 : std::clamp(joystickTrim + (control ? direction : 0), -1, 1);
#else
    _trimInput = joystickTrim;
#endif


    if( _front_wheel.spring().aircraftSteeringRequest() < -75 )	_front_wheel.spring().setSteeringAngle( -75);
    if( _front_wheel.spring().aircraftSteeringRequest() > 75 )	_front_wheel.spring().setSteeringAngle(75);

    if (_trimInput != 0)
        _trimReset = false;
    if (_trimInput || _trimReset)
        manualPitchTrimRequested();
    if (!normal)
        _elevatorCommand = std::isfinite(elevatorCommand) ? std::clamp(elevatorCommand, -elevatorLimit, elevatorLimit) : 0.0f;
    if (normal)
    {
#ifdef WIN32
        const auto axis=[](Qt::Key positive,Qt::Key negative) {
            return int(simulatorKeyDown(positive))-int(simulatorKeyDown(negative));
        };
        if (const int roll=axis(Qt::Key_6,Qt::Key_5))
            pilot.raw.roll=pilot.processed.roll=roll;
        if (const int yaw=axis(Qt::Key_8,Qt::Key_7))
            pilot.raw.yaw=pilot.processed.yaw=yaw;
        if (!control && direction)
            pilot.raw.pitch=pilot.processed.pitch=-direction;
        if (!control && simulatorKeyDown(SimulatorShortcuts::a320TrimNeutral))
            pilot={};
#endif
        setFlightControlPilot(pilot);
    }
    return true;
}

void BAAirbus320JSONRigidBody::clearMouseFlightCommands()
{
    setFlightControlPilot({});
    if (normalFlightControl())
    {
        _front_wheel.spring().setSteeringAngle(0.0f);
        return;
    }
    _elevatorCommand = 0.0f;
    _front_wheel.spring().setSteeringAngle(0.0f);
    hydraulics().setDeflection(_left_wing.element(0)->controlSurfaceN(0), 0.0f, 0.0f);
    hydraulics().setDeflection(_right_wing.element(0)->controlSurfaceN(0), 0.0f, 0.0f);
    hydraulics().setDeflection(_vertical_tail.element(0)->controlSurfaceN(0), 0.0f, 0.0f);
}

void BAAirbus320JSONRigidBody::readRollPitchCommands(float& roll, float& pitch)
{
    roll = hydraulics().getDeflection(_left_wing.element(0)->controlSurfaceN(0));
    pitch = _elevatorCommand;
}

std::optional<FlightControlDeflections> BAAirbus320JSONRigidBody::flightControlDeflections()
{
    float roll, pitch;
    readRollPitchCommands(roll, pitch);
    auto* rightAileron = _right_wing.element(0)->controlSurfaceN(0);
    return FlightControlDeflections{{roll, pitch},
        {_left_wing.element(0)->controlSurfaceN(0)->getDeflection(), _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection()},
        hydraulics().getDeflection(rightAileron), rightAileron->getDeflection(),
        mouseAileronLimit, mouseAileronLimit};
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
        // The A320 uses this attachment for its forward-facing left flight-deck seat.
        view->setPosition(toNonLocalTranslateFrame(Vector3D(-0.70, 4.80, -15.0)));
        view->setDescription("LeftSeat");
        break;
    case RightGearWheel :
        break;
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
    _parkingBrake = bApply;
    _left_wheel.spring().setAircraftBrake(bApply);
    _right_wheel.spring().setAircraftBrake(bApply);
}

bool BAAirbus320JSONRigidBody::onSyncKeyPress()
{
    return false;
}

void BAAirbus320JSONRigidBody::orderForceGroup(std::vector<GSForceGenerator*>& group)
{
    // Both main wings and both tails run at 15 Hz. The default group order
    // derives from pointer order, so explicitly run the wake sources first.
    std::stable_partition(group.begin(), group.end(), [this](const auto* generator) {
        return generator == &_left_wing || generator == &_right_wing;
    });
}

void BAAirbus320JSONRigidBody::configureAerodynamics(bool exactSymmetricPolar)
{
    using namespace A320CleanAerodynamics;
    namespace HighLift = A320HighLiftAerodynamics;
    const auto deviceCoverage = [](const AeroSectionSubElementForceGenerator& panel) {
        const auto [low, high] = std::minmax({std::abs(double(panel[0].x)), std::abs(double(panel[1].x)),
                                             std::abs(double(panel[2].x)), std::abs(double(panel[3].x))});
        return std::pair{HighLift::coverage(HighLift::flapInboard, low, high) +
                         HighLift::coverage(HighLift::flapOutboard, low, high),
                         HighLift::coverage(HighLift::slats, low, high)};
    };

    // Estimate the profile drag area of the existing lifting surfaces at
    // zero lift. Distribute the remaining airframe drag at existing wing points.
    const auto effectiveArea = [&](AeroForceGenerator& surface, bool flapOnly = false) {
        const Vector3D forward(0, 0, -1);
        double area = 0;
        for (size_t s = 0; s < surface.size(); ++s)
            for (size_t e = 0; e < surface.element(s)->size(); ++e)
            {
                const auto* strip = surface.element(s)->element(e);
                for (size_t p = 0; p < strip->size(); ++p)
                {
                    const auto* panel = strip->element(p);
                    const auto normal = panel->getNormal().toDouble();
                    const auto chord = panel->getNormalFlow();
                    const auto projected = (chord - normal * (chord * normal)).Unit();
                    const double vn = forward * normal, vc = forward * projected;
                    const double coverage = flapOnly ? deviceCoverage(*panel).first : 1.0;
                    area += panel->getArea() * (vn * vn + vc * vc) * coverage;
                }
            }
        return area;
    };

    constexpr double refArea = A320HighLiftReference::referenceAreaM2;
    constexpr double wingSourceSlope = 0.162;
    constexpr double wingSourceIntercept = 0.25;
    double unusedCl, wingCd0, tailCd0, finCd0, unusedCm;
    _wingAoaData.ClCdCm(-wingSourceIntercept / wingSourceSlope, unusedCl, wingCd0, unusedCm);
    _rudderAoaData.ClCdCm(0, unusedCl, finCd0, unusedCm);
    if (exactSymmetricPolar)
        tailCd0 = finCd0;
    else
        _elevatorAoaData.ClCdCm(0, unusedCl, tailCd0, unusedCm);
    const double wingArea = effectiveArea(_left_wing) + effectiveArea(_right_wing);
    const double tailArea = effectiveArea(_left_tail_wing) + effectiveArea(_right_tail_wing);
    const double finArea = effectiveArea(_vertical_tail);
    const double coveredDragArea = wingCd0 * wingArea + tailCd0 * tailArea + finCd0 * finArea;
    const double wingProfileIncrement = wingArea > 0
        ? std::max(0.0, aircraftZeroLiftDrag * refArea - coveredDragArea) / wingArea : 0;

    const double flapArea = effectiveArea(_left_wing, true) + effectiveArea(_right_wing, true);
    const double dragAreaScale = flapArea > 0 ? refArea / flapArea : 0;
    const auto configure = [this, deviceCoverage, dragAreaScale](AeroForceGenerator& surface, LiftModel model,
                                  double profileIncrement = 0, bool useExactTailPolar = false, bool isMainWing = false) {
        if (!(model.aspectRatio > 0))
            return;
        surface.setSectionFlowCorrection([this, model, profileIncrement, useExactTailPolar,
                                          isMainWing, deviceCoverage, dragAreaScale]
            (const AeroSectionSubElementForceGenerator& panel, double aoa, double mach,
             AeroForceGenerator::SectionCoefficients source, AeroForceGenerator::SectionCoefficients,
             double& cl, double& cd, double& cm, double&) {
            if (useExactTailPolar)
                _rudderAoaData.ClCdCm(aoa, source.cl, source.cd, source.cm);
            const double cleanLift = liftCoefficient(model, source.cl, mach);
            if (enabled)
            {
                cl = cleanLift;
                cd = source.cd + profileIncrement;
                cm = source.cm;
            }
            if (!isMainWing || (_highLift.flap <= 0 && _highLift.slat <= 0))
                return;

            const auto [flapCoverage, slatCoverage] = deviceCoverage(panel);
            const auto effect = HighLift::evaluate(aoa, _highLift.flap, _highLift.slat,
                flapCoverage, slatCoverage, attachedSlope(model, 0), dragAreaScale,
                aeroStudy()==AeroStudy::FlapProjection || aeroStudy()==AeroStudy::Combined);
            if (effect.cleanLookupAoA != aoa)
            {
                double shiftedCl, unusedCd, unusedCm;
                _wingAoaData.ClCdCm(effect.cleanLookupAoA, shiftedCl, unusedCd, unusedCm);
                cl += liftCoefficient(model, shiftedCl, mach) - cleanLift;
            }
            cl += effect.lift;
            cd += effect.profileDrag;
            cm += effect.moment;
        });
    };

    constexpr LiftModel mainWing{wingSpanMetres * wingSpanMetres / refArea, wingHalfChordSweepDeg,
        2 * pi, wingSourceSlope, 2.032, A320HighLiftReference::configurations.front().clMax};
    configure(_left_wing, mainWing, wingProfileIncrement, false, true);
    configure(_right_wing, mainWing, wingProfileIncrement, false, true);

    constexpr double symmetricSlope = 0.105;
    constexpr double symmetricPeak = 1.32;
    for (auto* tail : {&_left_tail_wing, &_right_tail_wing})
        configure(*tail, {tail->getAspectRatio(), tailHalfChordSweepDeg,
                          symmetricSlope / radians, symmetricSlope, symmetricPeak, symmetricPeak},
                  0, exactSymmetricPolar);
    configure(_vertical_tail, {_vertical_tail.getAspectRatio(), finHalfChordSweepDeg,
                               symmetricSlope / radians, symmetricSlope, symmetricPeak, symmetricPeak});
}

void BAAirbus320JSONRigidBody::addForceGenerators()
{
    std::string path = getPath();

    if( !_wingAoaData.load( path + "a320.afl" ) )
        std::cout << "Failed to load WingData : a320.afl";

    const bool exactSymmetricPolar = _rudderAoaData.loadTabulated(path + "NACA 0009 (symmetrical).afl");
    if (!exactSymmetricPolar)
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
        configureAerodynamics(exactSymmetricPolar);

        // The builder links the stabiliser pivot to panels that have an
        // elevator boundary. Its incidence also applies to the fixed tail skin.
        for (auto* tail : {&_left_tail_wing, &_right_tail_wing})
        {
            auto* stabiliser = tail->controlSurface0();
            if (!stabiliser)
                continue;
            for (std::size_t s = 0; s < tail->size(); ++s)
                for (std::size_t e = 0; e < tail->element(s)->size(); ++e)
                {
                    auto* strip = tail->element(s)->element(e);
                    for (std::size_t p = 0; p < strip->size(); ++p)
                        stabiliser->includePanel(strip->element(p));
                }
        }

        // The calibrated flap model supplies the increments. Keep the legacy
        // flap ratio, normal rotation and hinge-drag increment bypassed.
        for (auto* wing : {&_left_wing, &_right_wing})
            for (auto* flap : {wing->element(0)->controlSurfaceN(1), wing->element(1)->controlSurfaceN(0)})
                flap->useExternalAerodynamics();

        const auto configureIndependentHinge = [](AeroControlSurface* control) {
            control->preservePanelNeutralNormals();
            control->useBoundaryHingeRotation();
        };
        for (auto* wing : {&_left_wing, &_right_wing})
            for (auto* control : {wing->element(0)->controlSurfaceN(0), wing->element(0)->controlSurfaceN(2),
                                  wing->element(1)->controlSurfaceN(1)})
                configureIndependentHinge(control);
        configureIndependentHinge(_vertical_tail.element(0)->controlSurfaceN(0));

        const std::array spoilerControls{_left_wing.element(1)->controlSurfaceN(1),_left_wing.element(0)->controlSurfaceN(2),
            _right_wing.element(1)->controlSurfaceN(1),_right_wing.element(0)->controlSurfaceN(2)};
        initialiseSpoilers(_left_wing,_right_wing,spoilerControls);
        float fResponseRate = 80.0f;
        hydraulics().setResponseRate( _vertical_tail.element(0)->controlSurfaceN(0), fResponseRate );

        hydraulics().setResponseRate( _left_wing.element(0)->controlSurfaceN(0), fResponseRate);

        hydraulics().setResponseRate( _right_wing.element(0)->controlSurfaceN(0), fResponseRate );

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

