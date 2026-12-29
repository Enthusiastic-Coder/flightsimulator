#include "stdafx.h"
#include "AircraftEngineNozzleBleeder.h"
#include "AircraftEngineNozzleFeeder.h"
#include "GSRigidBody.h"
#include "JSONRigidBody.h"
#include "AerodynamicDiagnostics.h"
#include "HarrierRigidBody.h"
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
    if (!_reactionEnabled)
    {
        resetAssistance();
        if (hoverSettings.mode!=HarrierHover::Mode::Off)
            suspendHover();
    }
}

void AircraftEngineNozzleFeeder::clearAssistanceForReplay()
{
    if (_reactionEnabled || _reactionState.enabled || _reactionState.assistance.blend>0. ||
        _hover.output().drivingThrottle || _hover.output().activeMode!=HarrierHover::Mode::Off)
    {
        _reactionEnabled=false;
        _pilot={};
        _controller.reset();
        _hover.reset();
        _reactionState={};
    }
}

void AircraftEngineNozzleFeeder::prepareReaction(GSRigidBody& body,double dt)
{
    namespace R=HarrierReactionControl;
    _reactionState={};
    _reactionState.budget=_fThrustLeft;
    if (!_reactionEnabled)
        return;

    const auto& hover=_hover.output();
    if (hover.status==HarrierHover::Status::Ground || hover.status==HarrierHover::Status::Touchdown)
    {
        for (auto* jet:_reactionJets)
            jet->_pilotReactionRequest=0;
        return;
    }

    const auto rates=body.angularVelocity();
    const auto pitch=R::demand(hover.attitudeCommand?0.:_pilot.x,rates.x,R::referenceHz/4.,R::referenceHz*R::maximumPilotRate*.5);
    const auto yaw=R::demand(_pilot.y,rates.y,R::referenceHz/4.,R::referenceHz*R::maximumPilotRate*.5);
    const auto roll=R::demand(hover.attitudeCommand?0.:-_pilot.z,rates.z,R::referenceHz/16.,R::referenceHz*R::maximumPilotRate);
    const auto airspeed=body.relativeAirflow(getWeather(),body.cg()).Magnitude();
    _reactionState.enabled=true;
    _reactionState.pilot=_pilot;
    _reactionState.rates=rates;
    _reactionState.damping={pitch.neutralDamping,yaw.neutralDamping,roll.neutralDamping};
    _reactionState.airspeed=airspeed;
    _reactionState.speedFactor=R::speedGate(airspeed);
    _reactionState.nozzleFactor=_fEnergy;

    const auto inertia=static_cast<const JSONRigidBody&>(body).physicalInertia().toDouble();
    Vector3D target{
        (inertia*Vector3D(pitch.acceleration,0,0)).x,
        (inertia*Vector3D(0,yaw.acceleration,0)).y,
        (inertia*Vector3D(0,0,roll.acceleration)).z};
    const double authority=_reactionState.speedFactor*_reactionState.nozzleFactor;
    using HarrierAssistance::Mode;
    const bool activeHover=hover.activeMode!=HarrierHover::Mode::Off;
    if (activeHover || assistanceMode!=Mode::Stage5 || _controller.output().blend>0.)
    {
        const Vector3D pilot{hover.attitudeCommand?0.:_pilot.x,_pilot.y,hover.attitudeCommand?0.:-_pilot.z};
        const auto& assistance=_controller.step(activeHover?Mode::Attitude:assistanceMode,activeHover || manageReactionBudget,
            authority>1.e-4 && _fThrustLeft>0,body.getOrientation(),rates,pilot,dt,
            hover.attitudeCommand?&hover.reference:nullptr);
        _reactionState.assistance=assistance;
        const auto& a=assistance.acceleration;
        const Vector3D assistedTarget{(inertia*Vector3D(a.x,0,0)).x,(inertia*Vector3D(0,a.y,0)).y,
                                      (inertia*Vector3D(0,0,a.z)).z};
        target=target*(1.-assistance.blend)+assistedTarget*assistance.blend;
        _reactionState.requestedMoment=target;
    }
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
    double demand=0;
    Vector3D gatedForce,gatedMoment;
    for (std::size_t i=0;i<request.size();++i)
    {
        auto& jet=*_reactionJets[i];
        jet._pilotReactionRequest=std::isfinite(request[i])?float(request[i]*authority):0.f;
        demand+=std::abs(jet._pilotReactionRequest);
        if (_reactionState.assistance.blend>0.)
        {
            gatedForce+=jet._currentDirection.toDouble()*double(jet._pilotReactionRequest);
            gatedMoment+=lever[i]*double(jet._pilotReactionRequest);
        }
    }
    // Apply one scale to all requests to preserve paired and combined-axis
    // demands when the common thrust budget is scarce.
    _reactionState.scale=R::budgetScale(_fThrustLeft,demand);
    if (_reactionState.assistance.blend<=0.)
        return;

    const auto worldUp=body.position().Unit();
    const auto up=body.toLocalFrame(worldUp);
    // The Harrier schedules gravity and all aerodynamic surfaces ahead of
    // the feeder, except wheel drag and contact in the next scheduler tier.
    _reactionState.weight=body.getMass()*body.gravity().Magnitude();
    const auto before=AerodynamicCapture::worldWrench(body).force;
    _reactionState.aeroUp=before*worldUp+_reactionState.weight;
    _reactionState.supportSample=true;
    _reactionState.normalScale=_reactionState.scale;
    const double mainUp=mainDirection()*up;
    const double noBleedUp=_reactionState.aeroUp+_fThrustLeft*mainUp;
    const double loss=demand*mainUp-gatedForce*up;
    const auto managed=HarrierAssistance::managedScale(_reactionState.scale,demand,_fThrustLeft,
        noBleedUp,loss,_reactionState.weight);
    const double blend=_reactionState.assistance.managementBlend;
    _reactionState.scale+=(managed-_reactionState.scale)*blend;
    _reactionState.supportLimited=_reactionState.scale+1.e-6<_reactionState.normalScale;
    _reactionState.achievableMoment=gatedMoment*_reactionState.scale;
}

Vector3D AircraftEngineNozzleFeeder::mainDirection()
{
    Vector3D direction;
    double remainder=1.;
    for (const auto* jet:_nozzles)
        if (jet->_bThrustPercentage)
        {
            const double share=remainder*jet->_dW.x;
            direction+=jet->_currentDirection.toDouble()*share;
            remainder-=share;
        }
    direction+=getEngineDir().toDouble()*remainder;
    return direction;
}

void AircraftEngineNozzleFeeder::prepareHover(GSRigidBody& body,double dt)
{
    HarrierHover::Input in;
    in.manualThrottle=_thrust_percent;
    in.pilotAvailable=_reactionEnabled;
    if (hoverSettings.mode!=HarrierHover::Mode::Off)
    {
        auto& harrier=static_cast<HarrierJSONRigidBody&>(body);
        in.nozzle=harrier.nozzleDegrees();
        in.nozzleCommand=harrier.commandedNozzleDegrees();
        in.altitude=body.Height();
        in.position=body.position();
        in.up=in.position.Unit();
        in.attitude=body.getOrientation();
        in.velocity=QVRotate(in.attitude,body.velocityBody());
        in.levelHeading=body.getGPSLocation().makeQOrientation()*MathSupport<double>::MakeQHeading(body.getEuler().y);
        in.mainDirection=mainDirection();
        in.upFraction=QVRotate(in.attitude,in.mainDirection)*in.up;
        in.tas=body.relativeAirflow(getWeather(),body.cg()).Magnitude();
        in.mass=body.getMass();
        in.gravity=body.gravity().Magnitude();
        in.aero=AerodynamicCapture::worldWrench(body).force+in.up*(in.mass*in.gravity);
        in.aeroUp=in.aero*in.up;
        in.pilot=_pilot;
        in.ground=harrier.hoverGroundState();
        if (_reactionState.supportSample)
        {
            in.bleedLoss=std::clamp(_reactionState.budget*in.upFraction-_reactionState.propulsionUp,
                                    -.2*_reactionState.budget,.35*_reactionState.budget);
            in.verticalAcceleration=(_reactionState.aeroUp+_reactionState.propulsionUp-_reactionState.weight)/in.mass;
        }
    }
    const auto inverse=hoverSettings.mode!=HarrierHover::Mode::Off?estimateTurbofanInverse(body):TurbofanInverse{};
    in.available=inverse.available;
    _hover.step(hoverSettings,in,dt,[&](double force) { return inverse.throttle(force); });
}

void AircraftEngineNozzleFeeder::onApplyForce(Particle *p, double dt)
{
    auto& body = *static_cast<GSRigidBody*>(p);
    // Each solver evaluation has a fresh budget. The rotating nozzles decide
    // where this thrust acts, while reaction controls consume a share.
    const float manual=_thrust_percent;
    if (_hover.needsStep(hoverSettings.mode))
    {
        prepareHover(body,dt);
        if (_hover.output().drivingThrottle)
            _thrust_percent=float(_hover.output().throttle);
    }
    _fThrustLeft = static_cast<float>(advanceTurbofan(body, dt));
    _thrust_percent=manual;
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
    prepareReaction(body,dt);
    const bool reportSupport=_reactionState.supportSample;
    const auto before=reportSupport ? AerodynamicCapture::worldWrench(body).force : Vector3D{};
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
    if (reportSupport)
    {
        const auto propulsion=AerodynamicCapture::worldWrench(body).force-before;
        _reactionState.propulsionForce=body.toLocalFrame(propulsion);
        _reactionState.propulsionUp=propulsion*body.position().Unit();
        for (const auto* jet:_reactionJets)
            _reactionState.deliveredMoment+=jet->reactionLoad().moment;
    }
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
