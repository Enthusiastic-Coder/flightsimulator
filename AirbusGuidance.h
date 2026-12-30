#pragma once
#include "AirbusFlightControl.h"
#include <optional>

namespace AirbusAP
{
inline constexpr double radiansPerDegree=.017453292519943295;
enum class Lateral { Attitude, HeadingHold, Heading, TrackHold, Track };
enum class Vertical { Attitude, Altitude, Speed, Capture };

struct Navigation
{
    double heading=0, track=0, groundSpeed=0, altitude=0, climb=0;
    double energyRelief=0;
    bool trackValid() const { return std::isfinite(track) && std::isfinite(groundSpeed) && groundSpeed>=10; }
};

inline double bearing(double angle) { return std::fmod(std::fmod(angle,360.)+360.,360.); }
inline double difference(double target,double actual) { return std::remainder(target-actual,360.); }
inline bool usesTrack(Lateral mode) { return mode==Lateral::Track || mode==Lateral::TrackHold; }
inline double slew(double value,double target,double rate,double dt)
{
    return value+std::clamp(target-value,-rate*dt,rate*dt);
}

struct GuidanceParameters
{
    double turnTime,bankLimit,bankRate,heightTime,speedGain,loadRate;
};
inline constexpr GuidanceParameters narrow{9,22,5,12,.040,.14};
inline constexpr GuidanceParameters wide{11,20,4,14,.035,.11};

// The selection is consumed on a physics tick. Only the changed axis is recaptured.
struct Selection
{
    Lateral lateral=Lateral::Attitude;
    Vertical vertical=Vertical::Attitude;
    double direction=0, speed=0;
    std::optional<double> altitude;
    bool changeLateral=false, changeVertical=false;
};

struct GuidanceState
{
    Navigation nav;
    bool energyLimited=false;
    Lateral lateral=Lateral::Attitude;
    Vertical vertical=Vertical::Attitude;
    double direction=0, error=0, altitude=0, speed=0, speedReference=0;
    bool armed=false, lateralLimit=false, verticalLimit=false;
    const char* lateralReason="";
    const char* verticalReason="";
    bool selected() const { return lateral!=Lateral::Attitude || vertical!=Vertical::Attitude; }
    const char* lateralLabel() const
    {
        switch (lateral)
        {
        case Lateral::HeadingHold: return "HDG H";
        case Lateral::Heading: return "HDG";
        case Lateral::TrackHold: return "TRK H";
        case Lateral::Track: return "TRK";
        default: return "ATT";
        }
    }
    const char* verticalLabel() const
    {
        switch (vertical)
        {
        case Vertical::Speed: return armed ? "V/S [ALT]" : "V/S";
        case Vertical::Altitude: return "ALT";
        case Vertical::Capture: return "ALT*";
        default: return "ATT";
        }
    }
};

class Paths
{
public:
    void select(Lateral mode,double angle)
    {
        _pending.lateral=mode;
        _pending.direction=angle;
        _pending.changeLateral=true;
    }
    void select(Vertical mode,double speed,std::optional<double> altitude)
    {
        _pending.vertical=mode;
        _pending.speed=speed;
        _pending.altitude=altitude;
        _pending.changeVertical=true;
    }
    bool needed() const { return _pending.changeLateral || _pending.changeVertical || _usingLateral || _usingVertical; }

    template<class Diagnostics>
    void update(Diagnostics& ap,const Navigation& nav,const AirbusFBW::State& s,
                const GuidanceParameters& p,double maxDelta,double dt)
    {
        auto& g=ap.path;
        g.nav=nav;
        if (_pending.changeLateral)
        {
            g.lateralReason="";
            g.lateral=_pending.lateral;
            g.direction= g.lateral==Lateral::HeadingHold ? nav.heading :
                         g.lateral==Lateral::TrackHold ? nav.track : bearing(_pending.direction);
            _usingLateral=true;
            if (g.lateral==Lateral::Attitude) ap.reference.bank=s.bank;
        }
        if (usesTrack(g.lateral) && !nav.trackValid())
        {
            g.lateral=Lateral::Attitude;
            g.direction=0;
            ap.reference.bank=s.bank;
            g.lateralReason="Track unavailable - bank captured";
        }
        if (!_usingVertical) _lastClimb=nav.climb;
        if (_pending.changeVertical)
        {
            g.verticalReason="";
            g.vertical=_pending.vertical;
            g.armed=false;
            g.speed=0;
            g.altitude=nav.altitude;
            if (!_usingVertical || g.vertical!=Vertical::Speed) g.speedReference=nav.climb;
            _usingVertical=true;
            if (g.vertical==Vertical::Attitude) ap.reference.pitch=s.pitch;
            if (g.vertical==Vertical::Speed)
            {
                g.speed=_pending.speed;
                if (_pending.altitude)
                {
                    g.altitude=*_pending.altitude;
                    g.armed=(g.altitude-nav.altitude)*g.speed>0;
                    if (!g.armed) g.verticalReason="ALT not armed - select V/S towards target";
                }
            }
        }
        _pending={};
        g.error=0;
        g.lateralLimit=*g.lateralReason!=0;
        if (g.lateral!=Lateral::Attitude)
        {
            const bool track=usesTrack(g.lateral);
            g.error=difference(g.direction,track ? nav.track : nav.heading);
            // Small-angle coordinated turn approximation. No direct yaw command.
            const double v=track ? nav.groundSpeed : s.tas;
            const double bank=std::atan(g.error*radiansPerDegree*v/(9.80665*p.turnTime))/radiansPerDegree;
            g.lateralLimit=std::abs(bank)>p.bankLimit;
            ap.demand.bankTarget=std::clamp(bank,-p.bankLimit,p.bankLimit);
        }
        if (_usingLateral)
            ap.demand.bankTarget=slew(_last.bankTarget,ap.demand.bankTarget,p.bankRate,dt);
        if (g.energyLimited && g.verticalReason==energyReason) g.verticalReason="";
        g.energyLimited=false;
        g.verticalLimit=*g.verticalReason!=0;
        if (g.vertical!=Vertical::Attitude)
        {
            const double error=g.altitude-nav.altitude;
            if (g.armed && error*g.speed<=0)
            {
                g.armed=false;
                g.verticalReason="ALT passed before capture";
            }
            if (g.armed && nav.climb*error>0 && g.speed*error>0 &&
                std::abs(error)<=p.heightTime*std::max(std::abs(nav.climb),std::abs(g.speed)))
            {
                g.armed=false;
                g.vertical=Vertical::Capture;
            }
            if (g.vertical==Vertical::Capture && std::abs(error)<=2.5 && std::abs(nav.climb)<=.35)
                g.vertical=Vertical::Altitude;
            const double bound=g.vertical==Vertical::Capture ? std::abs(g.speed) : 6.;
            const double desired=g.vertical==Vertical::Speed ? g.speed :
                std::clamp(error/p.heightTime,-bound,bound);
            double effective=desired;
            if (nav.energyRelief>0 && desired>0)
                effective=std::max(0.,desired-nav.energyRelief);
            if (nav.energyRelief<0 && desired<0)
                effective=std::min(0.,desired-nav.energyRelief);
            if (effective!=desired)
            {
                g.verticalLimit=true;
                g.energyLimited=true;
                g.verticalReason=energyReason;
            }
            g.speedReference=slew(g.speedReference,effective,.85,dt);
            // Lead the measured vertical velocity to damp the observed long-period
            // response. No pitch-rate feedback or second bank compensation.
            const double acceleration=(nav.climb-_lastClimb)/dt;
            _acceleration+=(1-std::exp(-dt/.6))*(std::clamp(acceleration,-4.,4.)-_acceleration);
            const double demand=p.speedGain*(g.speedReference-nav.climb-1.8*_acceleration);
            g.verticalLimit|=std::abs(demand)>=maxDelta;
            ap.demand.deltaNz=std::clamp(demand,-maxDelta,maxDelta);
        }
        else _acceleration=0;
        _lastClimb=nav.climb;
        if (_usingVertical)
            ap.demand.deltaNz=slew(_last.deltaNz,ap.demand.deltaNz,p.loadRate,dt);
        _last=ap.demand;
    }
    void seed(const AirbusFBW::Guidance& last) { _last=last; }
private:
    static constexpr const char* energyReason="Energy limited";
    double _lastClimb=0, _acceleration=0;
    Selection _pending;
    bool _usingLateral=false, _usingVertical=false;
    AirbusFBW::Guidance _last;
};
}
