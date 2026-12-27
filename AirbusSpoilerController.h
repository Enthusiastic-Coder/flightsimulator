#pragma once

#include "AirbusSpoilerAerodynamics.h"

namespace AirbusSpoilers
{
struct Schedule
{
    std::array<double,4> speedbrake, roll;
    unsigned groupsPerWing;
    double lowSpeedKt, fullSpeedKt, machFadeStart, machFadeEnd;
    double conf3Factor, fullFactor, thrustInhibit, rtoKt;
};

// Fractions of the existing grouped actuator limits. These are simulator
// allocations, since the meshes do not contain every Airbus spoiler panel.
inline constexpr Schedule a320Schedule{{.46,.38},{.45,.62},2,115,155,.78,.86,.58,0,.82,72};
inline constexpr Schedule a380Schedule{{.60,.58,.50,.42},{0,.35,.53,.60},4,130,170,.83,.90,.82,.55,.86,75};

struct MainContact
{
    bool left=false, right=false;
    bool any() const { return left || right; }
    bool both() const { return left && right; }
};

struct Conditions
{
    MainContact contact;
    double groundKt=0, iasKt=0, mach=0, throttle=0;
    bool conf3=false, full=false;
};

enum class GroundStatus { Disabled, Disarmed, Airborne, Thrust, AwaitingTouchdown, Deployed, Bounce };
enum class SpeedbrakeStatus { Available, Ground, Thrust, Flaps, Airspeed, Limited };

class Controller
{
public:
    explicit Controller(const Schedule& schedule) : _schedule(schedule) {}

    bool rollEnabled=true;
    bool groundEnabled=true;
    bool armed=false;
    double speedbrake=0;

    void setRollDemand(double demand)
    {
        _rollDemand=std::isfinite(demand) ? std::clamp(demand,-1.,1.) : 0.;
    }
    double rollDemand() const { return _rollDemand; }
    void toggleDiagnosticSide(bool left)
    {
        auto& selected=left ? _manualLeft : _manualRight;
        selected=!selected;
    }
    void toggleDiagnosticDump() { _manualDump = !_manualDump; }
    void toggleDiagnosticSpeedbrake() { _manualSpeedbrake = !_manualSpeedbrake; }
    bool diagnosticActive() const { return _manualLeft || _manualRight || _manualDump || _manualSpeedbrake; }
    void reset()
    {
        armed=false;
        speedbrake=0;
        _manualLeft=_manualRight=_manualDump=_manualSpeedbrake=false;
        _airborneSeconds=0;
        _bounceRemaining=0;
        _landingReady=_rtoReady=_dumping=_groundCycleUsed=false;
        _previouslyArmed=false;
        _rollDemand=0;
        _targets={};
        contact={};
        groundStatus=GroundStatus::Disarmed;
        speedbrakeStatus=SpeedbrakeStatus::Available;
        groundEligible=false;
    }

    const std::array<double,maximumGroups>& update(const Conditions& c,double dt)
    {
        contact=c.contact;
        dt=std::max(0.,dt);
        constexpr double idle=.03, takeoff=.70, landingQualification=.6, bounceRetention=.6;
        const bool lowThrust=std::isfinite(c.throttle) && c.throttle<=idle;
        if (!contact.any())
            _airborneSeconds+=dt;
        else if (contact.both())
            _airborneSeconds=0;
        if (_airborneSeconds>=landingQualification)
        {
            _landingReady=true;
            _groundCycleUsed=false;
        }
        if (c.groundKt<35)
            _groundCycleUsed=false;
        if (!groundEnabled || !armed || !contact.any() || c.groundKt<35)
            _rtoReady=false;
        else if (!_groundCycleUsed && contact.both() && c.groundKt>=_schedule.rtoKt && c.throttle>=takeoff)
            _rtoReady=true;

        if (!contact.both() || !lowThrust)
            _manualDump=false;
        if (!_previouslyArmed && armed && contact.both() && !_dumping)
            _landingReady=false;
        _previouslyArmed=armed;

        // A bounce preserves touchdown qualification briefly. Full dump
        // targets are removed immediately unless both sides resolve contact.
        if (contact.both() && (!groundEnabled || !armed || !lowThrust || c.groundKt<35))
            _landingReady=false;
        if ((!lowThrust || !armed || !groundEnabled) && (_dumping || _bounceRemaining>0))
        {
            _landingReady=false;
            _bounceRemaining=0;
        }
        const bool bouncing=_dumping || _bounceRemaining>0;
        groundEligible=groundEnabled && armed && contact.both() && lowThrust &&
                       (_landingReady || _rtoReady || bouncing);
        _dumping=groundEligible;
        _bounceRemaining=groundEligible ? bounceRetention : std::max(0.,_bounceRemaining-dt);
        if (!contact.both() && bouncing && _bounceRemaining==0)
            _landingReady=false;
        if (groundEligible)
        {
            _groundCycleUsed=true;
            _rtoReady=false;
            _landingReady=false;
        }
        groundStatus=!groundEnabled ? GroundStatus::Disabled : !armed ? GroundStatus::Disarmed :
                     !lowThrust ? GroundStatus::Thrust : groundEligible ? GroundStatus::Deployed :
                     !contact.both() ? (_bounceRemaining>0 ? GroundStatus::Bounce : GroundStatus::Airborne) :
                     GroundStatus::AwaitingTouchdown;

        const double flap=c.full ? _schedule.fullFactor : c.conf3 ? _schedule.conf3Factor : 1.;
        const double speed=std::isfinite(c.iasKt) && std::isfinite(c.mach)
            ? ramp(c.iasKt,_schedule.lowSpeedKt,_schedule.fullSpeedKt) *
              (1.-ramp(c.mach,_schedule.machFadeStart,_schedule.machFadeEnd)) : 0.;
        speedbrakeStatus=contact.any() ? SpeedbrakeStatus::Ground :
                         !std::isfinite(c.throttle) || c.throttle>=_schedule.thrustInhibit ? SpeedbrakeStatus::Thrust :
                         flap==0 ? SpeedbrakeStatus::Flaps : speed==0 ? SpeedbrakeStatus::Airspeed :
                         speed*flap<1 ? SpeedbrakeStatus::Limited : SpeedbrakeStatus::Available;
        const double brake=(speedbrakeStatus==SpeedbrakeStatus::Available || speedbrakeStatus==SpeedbrakeStatus::Limited) &&
                           std::isfinite(speedbrake) ? std::clamp(speedbrake,0.,1.)*speed*flap : 0.;
        const double roll=rollEnabled && !contact.any() ? ramp(std::abs(_rollDemand),.10,1.) : 0.;
        for (unsigned i=0;i<_schedule.groupsPerWing;++i)
        {
            const double centre=brake*_schedule.speedbrake[i];
            const double difference=roll*roll*_schedule.roll[i];
            const double high=std::min(1.,centre+difference);
            const double low=std::min(centre,high-difference);
            const double manualSpeedbrake=_manualSpeedbrake ? .5 : 0.;
            const double left=std::max(manualSpeedbrake,_rollDemand<0 ? high : low);
            const double right=std::max(manualSpeedbrake,_rollDemand<0 ? low : high);
            _targets[i]=groundEligible || _manualDump || _manualLeft ? 1. : left;
            _targets[i+_schedule.groupsPerWing]=groundEligible || _manualDump || _manualRight ? 1. : right;
        }
        return _targets;
    }

    MainContact contact;
    GroundStatus groundStatus=GroundStatus::Disarmed;
    SpeedbrakeStatus speedbrakeStatus=SpeedbrakeStatus::Available;
    bool groundEligible=false;

private:
    static double ramp(double value,double start,double end)
    {
        return std::clamp((value-start)/(end-start),0.,1.);
    }

    const Schedule& _schedule;
    std::array<double,maximumGroups> _targets{};
    double _rollDemand=0, _airborneSeconds=0, _bounceRemaining=0;
    bool _manualLeft=false, _manualRight=false, _manualDump=false, _manualSpeedbrake=false;
    bool _previouslyArmed=false, _landingReady=false, _rtoReady=false, _dumping=false, _groundCycleUsed=false;
};
}
