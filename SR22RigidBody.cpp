#include "stdafx.h"
#include "SR22RigidBody.h"
#include "EngineResponse.h"

#include "AirProperties.h"
#include "GibraltarLayout.h"
#include "JSONRigidBodyBuilder.h"
#include "QtKeyState.h"
#include "SR22Reference.h"
#include "WorldSystem.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
// Supplied SR22_geometry.json, in the authored Y-up, -Z-forward frame.
const Vector3D propellerHub(0.000895, 1.15336, -3.58);
const Vector3D wheelCentres[] = {{0.00051, 0.11294, -3.10483},
                               {-1.5415, 0.19547, -1.0627}, {1.5408, 0.19547, -1.0627}};
constexpr double wheelRadii[] = {0.156, 0.1935, 0.1935};
constexpr double wheelLoads[] = {266, 567, 567};
}

SR22RigidBody::SR22RigidBody(Airport airport)
    : JSONRigidBody(airport == Airport::EGLL ? "SR22:SR22_EGLL" : "SR22:SR22_LXGB", Type::PLANE),
      _airport(airport)
{
    setMass(1400);
    const auto path = getPath();
    const char* files[] = {"sr22_clean.afl", "sr22_half.afl", "sr22_full.afl"};
    for (size_t i = 0; i < _wingPolars.size(); ++i)
        if (!_wingPolars[i].load(path + files[i]))
            throw std::runtime_error("SR22 wing polar unavailable");
    if (!_tailPolar.load(path + "sr22_tail.afl"))
        throw std::runtime_error("SR22 tail polar unavailable");

    addForceGenerator("gravity", &_gravity);
    addForceGenerator("left_wing", &_leftWing, 30);
    addForceGenerator("right_wing", &_rightWing, 30);
    addForceGenerator("left_tail_wing", &_leftTail, 30);
    addForceGenerator("right_tail_wing", &_rightTail, 30);
    addForceGenerator("vertical_tail", &_fin, 30);
    _propeller.setContactPoint(propellerHub);
    addForceGenerator("propeller", &_propeller, 30);

    const char* wheelNames[] = {"nose_wheel", "left_wheel", "right_wheel"};
    for (size_t i = 0; i < _wheels.size(); ++i)
    {
        auto& wheel = _wheels[i];
        auto& spring = wheel.spring();
        // The separator is the contact point. At static equilibrium its centre
        // must be one wheel radius above the contact patch.
        constexpr double equilibrium = 0.18;
        wheel.setContactPoint(wheelCentres[i] + Vector3D(0, equilibrium - wheelRadii[i], 0));
        spring.setChannelMass(wheelLoads[i]);
        spring.setMinEqLen(0.09, equilibrium, 0.065);
        spring.setSpringMass(22);
        spring.setSpringFriction(i == 0 ? 850 : 1300);
        spring.setRestitution(0.1);
        spring.setContactFrictionCoefficient(20);
        spring.setWheelRadius(wheelRadii[i]);
        spring.calculateSpringConstant();
        spring.reset();
        addForceGenerator(wheelNames[i], &wheel, 150);
    }

    JSONRigidBodyBuilder(this).build(path + "SR22.body");
    if (_leftWing.size() != 3 || _rightWing.size() != 3 ||
        _leftTail.size() != 1 || _rightTail.size() != 1 || _fin.size() != 1 ||
        _leftWing.element(2)->controlSurfaceCount() != 1 || _rightWing.element(2)->controlSurfaceCount() != 1 ||
        _leftTail.element(0)->controlSurfaceCount() != 1 || _rightTail.element(0)->controlSurfaceCount() != 1 ||
        _fin.element(0)->controlSurfaceCount() != 1)
        throw std::runtime_error("SR22 aerodynamic geometry is incomplete");

    for (auto* wing : {&_leftWing, &_rightWing})
        wing->setSectionLookup([this](double aoa, double& cl, double& cd, double& cm) {
            const double progress = std::clamp(_flapDegrees / 16.0, 0.0, 2.0);
            const auto lower = static_cast<size_t>(progress);
            const auto upper = std::min(lower + 1, _wingPolars.size() - 1);
            double nextCl, nextCd, nextCm;
            _wingPolars[lower].ClCdCm(aoa, cl, cd, cm);
            _wingPolars[upper].ClCdCm(aoa, nextCl, nextCd, nextCm);
            cl = SR22Reference::mix(cl, nextCl, progress - lower);
            cd = SR22Reference::mix(cd, nextCd, progress - lower);
            cm = SR22Reference::mix(cm, nextCm, progress - lower);
        });
    for (auto* control : {rollSurface(_leftWing), rollSurface(_rightWing), pitchSurface(_leftTail),
                         pitchSurface(_rightTail), pitchSurface(_fin)})
        hydraulics().setResponseRate(control, 80);

    positionAtAirport();
}

void SR22RigidBody::Propeller::onApplyForce(Particle* particle, double dt)
{
    auto& body = *static_cast<GSRigidBody*>(particle);
    const auto relative = body.getTotalBodyVelocity(propellerHub)
        - body.toLocalGroundFrame(getWeather()->getWindFromPosition(propellerHub));
    constexpr double idlePower = SR22Reference::idlePowerFraction;
    constexpr double idleRpm = SR22Reference::idleRpm;
    const double target = idlePower + (1 - idlePower) * std::pow(std::clamp(throttle / 100.0, 0.0, 1.0), 1.18);
    powerFraction = advanceEngineResponse(powerFraction, target, dt, 0.28, 0.42);
    const double normalizedPower = std::clamp((powerFraction - idlePower) / (1 - idlePower), 0.0, 1.0);
    const double rpmTarget = idleRpm + (SR22Reference::rpmRated - idleRpm) * std::sqrt(normalizedPower);
    rpm = static_cast<float>(advanceEngineResponse(rpm, rpmTarget, dt, 0.24, 0.34));
    thrustNewtons = SR22Reference::thrust(powerFraction, AirProperties::Density(body.Height()), -relative.z);
    engineSample = 1;
    body.setBodyFrame();
    applyForce(particle, Vector3D(0, 0, -thrustNewtons));
}

void SR22RigidBody::initialiseGeometry()
{
    setCG(Vector3D(0, 1.0, -1.45));
    setInertiaMatrix(physicalInertia().toDouble());
}

Matrix3x3F SR22RigidBody::physicalInertia() const
{
    return {3000, 0, 0, 0, 4650, 0, 0, 0, 1800};
}

std::optional<BoundingBox> SR22RigidBody::renderBounds() const
{
    return BoundingBox({-6.1f, -0.2f, -4.0f}, {6.1f, 2.8f, 4.1f});
}

void SR22RigidBody::positionAtAirport()
{
    if (_airport == Airport::LXGB)
    {
        setPosition(GPSLocation(GibraltarLayout::eastLat, GibraltarLayout::eastLon, 0.10)
                    + QVRotate(MathSupport<float>::MakeQHeading(GibraltarLayout::heading), Vector3F(0, 0, 253)));
        setEuler(0, 267.5, 0);
    }
    else
    {
        // Use the south runway centreline beyond the A320's eastern start.
        setPosition(GPSLocation(51.464950, -0.434100, 0.10)
                    + QVRotate(MathSupport<float>::MakeQHeading(-90.28f), Vector3F(0, 0, -420)));
        setEuler(0, 269.72, 0);
    }
    setVelocity(0, 0, 0);
    setAngularVelocity(0, 0, 0);
}

void SR22RigidBody::airResetPos()
{
    reset();
    positionAtAirport();
    HeightData ground;
    if (auto* world = _propeller.getWorld(); world && world->getHeightFromPosition(getGPSLocation(), ground))
        setPosition(GPSLocation(getGPSLocation()._lat, getGPSLocation()._lng, 0.10 - ground.Height() + getGPSLocation()._height));
    _flapDetent = 0;
    _flapDegrees = 0.0;
    _propeller.throttle = 0.0f;
    _propeller.rpm = SR22Reference::idleRpm;
    _propeller.powerFraction = SR22Reference::idlePowerFraction;
    _propeller.thrustNewtons = 0;
    _propeller.engineSample = 1;
    _brakes = false;
}

void SR22RigidBody::updateCameraView()
{
    JSONRigidBody::updateCameraView();
    if (getCameraProvider()->curViewIdx() == CockpitForwards)
        getCameraProvider()->getCameraView()->setPosition(toNonLocalTranslateFrame(Vector3D(-0.33, 1.71, -1.47)));
}

AeroControlSurface* SR22RigidBody::rollSurface(AeroForceGenerator& wing)
{
    return wing.element(2)->controlSurfaceN(0);
}

AeroControlSurface* SR22RigidBody::pitchSurface(AeroForceGenerator& tail)
{
    return tail.element(0)->controlSurfaceN(0);
}

void SR22RigidBody::readRollPitchCommands(float& roll, float& pitch)
{
    roll = hydraulics().getDeflection(rollSurface(_leftWing));
    pitch = hydraulics().getDeflection(pitchSurface(_leftTail));
}

std::optional<FlightControlDeflections> SR22RigidBody::flightControlDeflections()
{
    float roll, pitch;
    readRollPitchCommands(roll, pitch);
    return FlightControlDeflections{{roll, pitch},
        {rollSurface(_leftWing)->getDeflection(), pitchSurface(_leftTail)->getDeflection()}};
}

void SR22RigidBody::setPower(float percent)
{
    _propeller.throttle = std::clamp(percent, 0.0f, 100.0f);
}

bool SR22RigidBody::onMouseWheel(int delta)
{
    setPower(_propeller.throttle + delta);
    return true;
}

bool SR22RigidBody::onAsyncKeyPress(IScreenMouseInfo* screen, float dt)
{
    const auto axis = [](Qt::Key minus, Qt::Key plus) {
        return static_cast<int>(simulatorKeyDown(plus)) - static_cast<int>(simulatorKeyDown(minus));
    };
    setPower(_propeller.throttle + 35 * dt * axis(Qt::Key_PageDown, Qt::Key_PageUp));
    float roll = 20.0f * axis(Qt::Key_3, Qt::Key_4);
    float pitch = 20.0f * axis(Qt::Key_6, Qt::Key_5);
    float yaw = 25.0f * axis(Qt::Key_7, Qt::Key_8);
    const bool mouse = isUsingMouse();
    if (mouse)
    {
        const auto& input = screen->mouseFlightInput();
        roll = static_cast<float>(input.processed.roll * 20.0);
        pitch = static_cast<float>(input.processed.pitch * 20.0);
        int x, y, width, height;
        screen->GetMousePos(x, y);
        screen->GetScreenDims(width, height);
        yaw = input.suppressed ? 0.0f : std::clamp((x - width / 2) / 20.0f, -25.0f, 25.0f);
    }
    const float tolerance = mouse ? 0.0f : Hydraulics::defaultTolerance;
    hydraulics().setDeflection(rollSurface(_leftWing), roll, tolerance);
    hydraulics().setDeflection(rollSurface(_rightWing), -roll, tolerance);
    hydraulics().setDeflection(pitchSurface(_leftTail), pitch, tolerance);
    hydraulics().setDeflection(pitchSurface(_rightTail), pitch, tolerance);
    hydraulics().setDeflection(pitchSurface(_fin), yaw);
    _wheels[0].spring().setSteeringAngle(yaw);
    const bool braking = _brakes || simulatorKeyDown(Qt::Key_B);
    for (size_t i = 1; i < _wheels.size(); ++i)
        _wheels[i].spring().setDrivingState(braking ? SpringModel::DrivingState::BRAKE : SpringModel::DrivingState::NEUTRAL);
    return true;
}

void SR22RigidBody::airFlapIncr(int increment)
{
    if (getState() != STATE::PLAYBACK)
        _flapDetent = std::clamp(_flapDetent + increment, 0, 2);
}

int SR22RigidBody::flapDetent(bool playback) const
{
    return playback && !_propeller.engineSample ? std::clamp(static_cast<int>(std::lround(_flapDegrees / 16)), 0, 2)
                                                 : _flapDetent;
}

float SR22RigidBody::getPowerOutput(int)
{
    return getState() == STATE::PLAYBACK && !_propeller.engineSample ? _propeller.throttle
        : static_cast<float>(100 * _propeller.powerFraction);
}

void SR22RigidBody::update(double dt)
{
    JSONRigidBody::update(dt);
    _flapDegrees = SR22Reference::updateFlap(_flapDegrees, _flapDetent, dt);
    _propeller.phase += 6 * _propeller.rpm * dt;
    _visualTime += dt;
}

void SR22RigidBody::setRecorderHook(FlightRecorder& recorder)
{
    JSONRigidBody::setRecorderHook(recorder);
    recorder.addDataRef(_flapDegrees);
    recorder.addDataRef(_propeller.throttle);
    recorder.addDataRef(_propeller.rpm);
    recorder.addDataRef(_propeller.phase);
    recorder.addDataRef(_visualTime);
}

void SR22RigidBody::hookAdditionalReplayChannels(FlightRecorder& recorder)
{
    constexpr unsigned int version = 6;
    recorder.addOptionalDataRef(_flapDetent, true, version, 2);
    recorder.addOptionalDataRef(_propeller.powerFraction, false, version);
    recorder.addOptionalDataRef(_propeller.thrustNewtons, false, version);
    recorder.addOptionalDataRef(_propeller.engineSample, true, version);
}

AircraftExteriorPose SR22RigidBody::exteriorPose()
{
    AircraftExteriorPose pose;
    pose.time = _visualTime;
    pose.propellerAngle = static_cast<float>(std::fmod(_propeller.phase, 360.0));
    pose.flapLeft = pose.flapRight = static_cast<float>(_flapDegrees);
    pose.aileronLeft = rollSurface(_leftWing)->getDeflection();
    pose.aileronRight = rollSurface(_rightWing)->getDeflection();
    pose.elevatorLeft = pitchSurface(_leftTail)->getDeflection();
    pose.elevatorRight = pitchSurface(_rightTail)->getDeflection();
    pose.rudder = pitchSurface(_fin)->getDeflection();
    pose.steering = static_cast<float>(_wheels[0].spring().getSteeringAngle());
    for (size_t i = 0; i < _wheels.size(); ++i)
    {
        pose.suspension[i] = static_cast<float>(_wheels[i].spring().displacementDistance());
        pose.wheelAngle[i] = static_cast<float>(_wheels[i].spring().wheelAnglePosition());
    }
    return pose;
}

void SR22RigidBody::renderMesh(Renderer* renderer, unsigned int shadowMaps)
{
    _exterior.render(*renderer, exteriorPose(), shadowMaps);
}
