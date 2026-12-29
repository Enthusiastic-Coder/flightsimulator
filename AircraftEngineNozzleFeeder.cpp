#include "stdafx.h"
#include "AircraftEngineNozzleBleeder.h"
#include "AircraftEngineNozzleFeeder.h"
#include "GSRigidBody.h"
#include "JSONRigidBody.h"
#include "AerodynamicDiagnostics.h"
#include <algorithm>
#include <cmath>

AircraftEngineNozzleFeeder::AircraftEngineNozzleFeeder() :
    AircraftEngineForceGenerator(ThrustResponse::HarrierPegasus408),
	_fThrustLeft(0.0f),
	_bBleedOn(false),
	_fEnergy(0.0f)
{
}

void AircraftEngineNozzleFeeder::setReactionJets(
    const std::array<AircraftEngineNozzleBleeder*,HarrierReactionControl::Count>& jets)
{
    _reactionJets=jets;
    for (auto* jet:_reactionJets)
        attachBleeder(jet);
}

void AircraftEngineNozzleFeeder::setReactionInput(const Vector3F& pilot,bool enabled)
{
    _reactionEnabled=enabled && std::isfinite(pilot.x) && std::isfinite(pilot.y) && std::isfinite(pilot.z);
    _pilot=_reactionEnabled?pilot.toDouble():Vector3D{};
}

void AircraftEngineNozzleFeeder::prepareReaction(GSRigidBody& body)
{
    namespace R=HarrierReactionControl;
    _reactionState={};
    _reactionState.budget=_fThrustLeft;
    if (!_reactionEnabled)
        return;

    const auto rates=body.angularVelocity();
    const auto pitch=R::demand(_pilot.x,rates.x,R::referenceHz/4.,R::referenceHz*R::maximumPilotRate*.5);
    const auto yaw=R::demand(_pilot.y,rates.y,R::referenceHz/4.,R::referenceHz*R::maximumPilotRate*.5);
    const auto roll=R::demand(-_pilot.z,rates.z,R::referenceHz/16.,R::referenceHz*R::maximumPilotRate);
    const auto airspeed=body.relativeAirflow(getWeather(),body.cg()).Magnitude();
    _reactionState.enabled=true;
    _reactionState.pilot=_pilot;
    _reactionState.rates=rates;
    _reactionState.damping={pitch.neutralDamping,yaw.neutralDamping,roll.neutralDamping};
    _reactionState.airspeed=airspeed;
    _reactionState.speedFactor=R::speedGate(airspeed);
    _reactionState.nozzleFactor=_fEnergy;

    const auto inertia=static_cast<const JSONRigidBody&>(body).physicalInertia().toDouble();
    const Vector3D target{
        (inertia*Vector3D(pitch.acceleration,0,0)).x,
        (inertia*Vector3D(0,yaw.acceleration,0)).y,
        (inertia*Vector3D(0,0,roll.acceleration)).z};
    std::array<Vector3D,R::Count> lever{};
    for (std::size_t i=0;i<lever.size();++i)
    {
        const auto& jet=*_reactionJets[i];
        lever[i]=(jet.getContactPoint()-body.cg())^jet._currentDirection.toDouble();
    }
    const auto projectedForce=[](const Vector3D& arm,const Vector3D& moment) {
        const double leverage=arm*arm;
        return leverage>1.e-9 ? (arm*moment)/leverage : 0.;
    };
    std::array<double,R::Count> request{};
    const double differential=projectedForce(lever[R::RightWing]-lever[R::LeftWing],{0,0,target.z});
    request[R::LeftWing]=-differential;
    request[R::RightWing]=differential;
    const auto pitchJet=target.x>=0 ? R::FrontPitch : R::RearPitch;
    request[pitchJet]=std::max(0.,projectedForce(lever[pitchJet],{target.x,0,0}));
    request[R::RearYaw]=projectedForce(lever[R::RearYaw],{0,target.y,0});
    const double authority=_reactionState.speedFactor*_reactionState.nozzleFactor;
    double demand=0;
    for (std::size_t i=0;i<request.size();++i)
    {
        auto& jet=*_reactionJets[i];
        jet._pilotReactionRequest=std::isfinite(request[i])?float(request[i]*authority):0.f;
        demand+=std::abs(jet._pilotReactionRequest);
    }
    // Apply one scale to all requests to preserve paired and combined-axis
    // demands when the common thrust budget is scarce.
    _reactionState.scale=R::budgetScale(_fThrustLeft,demand);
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
    prepareReaction(body);
	_bBleedOn = true;
	for (auto&it : _nozzles)
	{
		it->onApplyForce(p, dt);
	}
	_bBleedOn = false;

    if (_reactionEnabled)
        if (auto* capture=static_cast<JSONRigidBody&>(body).aerodynamicCapture(); capture && capture->collectFlow)
        {
            auto& frame=capture->flow;
            frame.hasReactionLoads=true;
            for (std::size_t i=0;i<_reactionJets.size();++i)
            {
                const auto& jet=*_reactionJets[i];
                const auto& load=jet.reactionLoad();
                frame.reactionLoads[i]={static_cast<int>(ForceGroup::LeftEngine),jet.getContactPoint(),load.force,load.moment};
            }
        }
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
