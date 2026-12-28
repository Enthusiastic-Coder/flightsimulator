#pragma once

#include <algorithm>
#include <cmath>

namespace AirbusFlare
{
enum class Mode { Off, Standby, Armed, Flare, Touchdown, GoAround };

inline const char* modeName(Mode mode)
{
    switch (mode)
    {
    case Mode::Off: return "Off";
    case Mode::Standby: return "Standby";
    case Mode::Armed: return "Armed";
    case Mode::Flare: return "Flare";
    case Mode::Touchdown: return "Touchdown / bounce";
    case Mode::GoAround: return "Go-around";
    }
    return "";
}

struct Parameters
{
    double entryMetres, cueMetres, stickGain, rateDamping, stabilityGain;
    bool pitchWashout;
    double speedCueGain=.10;
};

// Public phase heights with provisional simulator control gains.
inline constexpr Parameters a320{15.24,9.144,25,1.05,.85,true};
inline constexpr Parameters a380{30.48,15.24,25,1.20,.28,false};

struct Input
{
    bool enabled, valid, landingConfiguration, loaded, goAround;
    double clearance, verticalSpeed, pitch, pitchRate, stick, direct, previous, groundSpeed;
};

struct Diagnostic
{
    Mode mode=Mode::Off;
    double clearance=-1, entryPitch=0, referencePitch=0, blend=0, target=0;
    bool protectionPriority=false, holdTrim=false;
    double seed=0, pilotTerm=0, rateTerm=0, restoringCue=0, speedCue=0;
};

class Computer
{
public:
    Diagnostic update(double dt,const Input& s,const Parameters& p)
    {
        const auto previous=_diagnostic.mode;
        const bool valid=s.valid && std::isfinite(s.clearance) && s.clearance>=0 &&
            std::isfinite(s.verticalSpeed) && std::isfinite(s.groundSpeed);
        const bool aboveEntry=valid && s.clearance>p.entryMetres+6;
        auto& d=_diagnostic;
        d.clearance=s.clearance;
        if (!s.enabled)
            d.mode=Mode::Off;
        else if (s.goAround && (previous==Mode::Flare || previous==Mode::Armed ||
                                previous==Mode::GoAround || _hasFlared))
            d.mode=Mode::GoAround;
        else if (s.loaded)
            d.mode=Mode::Touchdown;
        else if (aboveEntry && s.landingConfiguration && !s.goAround)
        {
            d.mode=Mode::Armed;
            _hasFlared=false;
        }
        else if (previous==Mode::Touchdown || previous==Mode::GoAround)
            d.mode=previous; // A bounce cannot capture a new low-altitude reference.
        else if (!valid || !s.landingConfiguration)
            d.mode=Mode::Standby;
        else if (previous==Mode::Armed && s.clearance<=p.entryMetres && s.verticalSpeed<-.35)
        {
            d.mode=Mode::Flare;
            d.entryPitch=d.referencePitch=s.pitch;
            _seed=s.previous+p.stickGain*s.stick-p.rateDamping*s.pitchRate;
            _cueTime=0;
            _groundSpeed=s.groundSpeed;
            _hasFlared=true;
        }
        else if (previous==Mode::Off)
            d.mode=Mode::Standby;

        const bool active=d.mode==Mode::Flare;
        if (active && p.pitchWashout)
        {
            if (s.clearance<=p.cueMetres || _cueTime>0)
                _cueTime=std::min(8.,_cueTime+dt);
            d.referencePitch=d.entryPitch+std::min(0.,-2-d.entryPitch)*_cueTime/8.;
        }
        // The A380 adds a speed-dependent restoring cue near the runway.
        const double nearGround=valid ? std::clamp(1-s.clearance/p.cueMetres,0.,1.) : 0;
        const double speedCue=p.pitchWashout ? 0 : p.speedCueGain*std::clamp(_groundSpeed-s.groundSpeed,0.,12.)*nearGround;
        const double stability=p.stabilityGain*(p.pitchWashout ? 1 : nearGround);
        if ((active || d.blend>0) && std::isfinite(s.pitch) && std::isfinite(s.pitchRate) && std::isfinite(s.groundSpeed))
        {
            const double cue=std::clamp(stability*(s.pitch-d.referencePitch)+speedCue,-4.,4.);
            const double local=_seed-p.stickGain*s.stick+p.rateDamping*s.pitchRate+cue;
            const double fullAuthority=std::clamp((std::abs(s.stick)-.65)/.35,0.,1.);
            d.target=local+(s.direct-local)*fullAuthority;
            d.seed=_seed;
            d.pilotTerm=-p.stickGain*s.stick;
            d.rateTerm=p.rateDamping*s.pitchRate;
            d.restoringCue=cue;
            d.speedCue=speedCue;
        }
        else
            d.seed=d.pilotTerm=d.rateTerm=d.restoringCue=d.speedCue=0;
        const double targetBlend=active ? 1. : 0.;
        d.blend+=std::clamp(targetBlend-d.blend,-dt/.45,dt/.6);
        d.holdTrim=active || d.blend>0;
        return d;
    }

private:
    Diagnostic _diagnostic;
    double _seed=0, _cueTime=0, _groundSpeed=0;
    bool _hasFlared=false;
};
}
