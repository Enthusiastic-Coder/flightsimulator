#pragma once

#include "AirbusGuidance.h"
#include <optional>

namespace AirbusAP
{
// Reserved guidance inputs. Stage 1 consumes only the captured attitude.
struct SelectedTargets
{
    std::optional<double> headingDeg, trackDeg, altitudeM, verticalSpeedMps, flightPathDeg, speedKnots;
    std::optional<double> lateralDeviationM, verticalDeviationM, localiserDots, glideslopeDots;
};

inline const char* alphaReason(const AirbusFBW::State& s,bool isWide)
{
    return s.mach>(isWide?.89:.82)+1e-5 || s.mach<.1-1e-5 ?
        "Mach outside alpha table" : "Alpha envelope unavailable";
}
struct Configuration { double pitchGain, maxDeltaNz, transferSeconds; GuidanceParameters paths; bool wideBody=false; };
inline constexpr Configuration a320{.075,.30,.8,narrow};
inline constexpr Configuration a380{.055,.25,1.2,wide,true};
struct Reference { double pitch=0, bank=0; };

inline AirbusFBW::Guidance guidance(const Reference& ref,const AirbusFBW::State& s,const Configuration& c)
{
    return {std::clamp(c.pitchGain*(ref.pitch-s.pitch),-c.maxDeltaNz,c.maxDeltaNz),ref.bank};
}

enum class Mode { Off, Requested, Engaging, Engaged, Inhibited };
struct Diagnostic
{
    GuidanceState path;
    Mode mode=Mode::Off;
    const char* reason="Off";
    Reference reference;
    AirbusFBW::Guidance demand;
    double blend=0;
    bool limited=false, overrideByPilot=false;
    bool active() const { return mode==Mode::Engaging || mode==Mode::Engaged; }
    bool requested() const { return active() || mode==Mode::Requested; }
    const char* status() const
    {
        if (mode==Mode::Inhibited) return "AP INHIB";
        if (mode==Mode::Requested) return "AP REQ";
        if (mode==Mode::Engaging) return "AP CAP";
        if (active()) return limited ? "AP TEST LIM" : "AP TEST";
        return "AP OFF";
    }
};

class Controller
{
public:
    const Diagnostic& diagnostics() const { return _d; }
    void select(Lateral mode,double angle=0)
    {
        if (_d.active() && std::isfinite(angle)) _paths.select(mode,angle);
    }
    void select(Vertical mode,double speed=0,std::optional<double> altitude={})
    {
        if (_d.active() && mode!=Vertical::Capture && std::isfinite(speed) && std::abs(speed)<=31 &&
            (!altitude || std::isfinite(*altitude)))
            _paths.select(mode,speed,altitude);
    }
    void reset() { *this=Controller{}; }
    void disconnect(const char* reason,bool manual=false)
    {
        _paths={};
        _d={};
        _d.reason=reason;
        _d.overrideByPilot=manual;
    }
    void request(bool normal)
    {
        if (_d.requested()) return;
        reset();
        _d.mode=normal ? Mode::Requested : Mode::Inhibited;
        _d.reason=normal ? "Awaiting physics step" : "Select Normal Law";
    }

    const AirbusFBW::Guidance* update(double dt,const AirbusFBW::State& s,const AirbusFBW::Diagnostic& law,
                                        const AirbusFBW::Pilot& pilot,const Configuration& c,
                                        double clearance,bool trimEnabled,const Navigation& nav={})
    {
        if (!_d.requested() || !(dt>0) || !std::isfinite(dt)) return nullptr;
        const auto& axes=pilot.processed;
        const bool capturing=_d.mode==Mode::Requested;
        const double stick=std::max({std::abs(axes.pitch),std::abs(axes.roll),std::abs(axes.yaw)});
        const char* inhibit=nullptr;
        if (!std::isfinite(axes.pitch) || !std::isfinite(axes.roll) || !std::isfinite(axes.yaw))
            inhibit="Invalid pilot input";
        else if (stick>=(capturing ? .05 : .10))
        {
            disconnect(capturing ? "Centre pilot controls" : "Pilot takeover",!capturing);
            if (capturing) _d.mode=Mode::Inhibited;
            return nullptr;
        }
        else if (s.wow) inhibit="Loaded wheels";
        else if (!std::isfinite(clearance) || clearance<60) inhibit="Low or unavailable terrain clearance";
        else if (!s.loadMeasured || !std::isfinite(s.nz)) inhibit="Load measurement unavailable";
        else if (!s.valid || !std::isfinite(s.alpha) || !std::isfinite(s.qbar) || !std::isfinite(s.tas)) inhibit="Invalid air or motion data";
        else if (!s.alphaEnvelope || !std::isfinite(s.alphaProt))
            inhibit=alphaReason(s,c.wideBody);
        else if (s.qbar<1800) inhibit="Dynamic pressure below 1800 Pa";
        else if (s.tas<38) inhibit="TAS below 38 m/s";
        else if (law.phase!=AirbusFBW::Phase::Flight || law.flare.blend>0) inhibit="Flight law unavailable";
        else if (s.alpha>=s.alphaProt || (law.flags & (AirbusFBW::Alpha|AirbusFBW::Pitch|AirbusFBW::Bank|AirbusFBW::Load)))
            inhibit="Envelope limit";
        else if (!std::isfinite(s.pitch) || !std::isfinite(s.bank) || !std::isfinite(s.pitchRate) ||
                 !std::isfinite(s.rollRate) || !std::isfinite(s.yawRate) || !std::isfinite(s.tas) ||
                 !std::isfinite(s.qbar) || !std::isfinite(law.requestedNz) || !std::isfinite(law.bankTarget) ||
                 !std::isfinite(law.bankCompensation)) inhibit="Invalid flight data";
        else if (std::abs(s.bank)>33 || s.pitch>20 || s.pitch< -9 ||
                 std::abs(s.pitchRate)>10 || std::abs(s.rollRate)>15 || std::abs(s.yawRate)>10)
            inhibit="Attitude or rate outside test range";
        if (_paths.needed() && (!std::isfinite(nav.heading) || !std::isfinite(nav.altitude) ||
                                !std::isfinite(nav.climb))) inhibit="Navigation unavailable";
        if (inhibit)
        {
            disconnect(inhibit);
            _d.mode=Mode::Inhibited;
            return nullptr;
        }
        if (capturing)
        {
            _d.reference={s.pitch,s.bank};
            _initial={law.requestedNz-law.bankCompensation,law.bankTarget};
            _d.mode=Mode::Engaging;
        }
        else
            _d.blend=std::min(1.,_d.blend+dt/c.transferSeconds);
        const auto target=guidance(_d.reference,s,c);
        const auto mix=AirbusFBW::ramp(_d.blend,0.,1.);
        _d.demand={AirbusFBW::lerp(_initial.deltaNz,target.deltaNz,mix),
                   AirbusFBW::lerp(_initial.bankTarget,target.bankTarget,mix)};
        if (_d.blend>=1.) _d.mode=Mode::Engaged;
        _d.path.nav=nav;
        if (_paths.needed())
            _paths.update(_d,nav,s,c.paths,c.maxDeltaNz,dt);
        else
            _paths.seed(_d.demand);
        const bool saturated=(_d.path.vertical==Vertical::Attitude && std::abs(target.deltaNz)>=c.maxDeltaNz)
            || law.positionAxes || law.rateAxes || _d.path.lateralLimit || _d.path.verticalLimit;
        _d.limited=!trimEnabled || saturated;
        _d.reason=saturated ? "Control limited" : !trimEnabled ? "Manual stabiliser trim" :
            _d.path.selected() ? "Selected guidance" : "Attitude reference";
        return &_d.demand;
    }
private:
    Paths _paths;
    Diagnostic _d;
    AirbusFBW::Guidance _initial;
};
}
