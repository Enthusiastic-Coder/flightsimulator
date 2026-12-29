#pragma once

#include "HarrierReactionControl.h"
#include <jibbs/math/Quarternion.h>

namespace HarrierAssistance
{
enum class Mode { Stage5, Rate, Attitude };

constexpr double blendSeconds=.35;
constexpr double holdGain=1.25;
constexpr double maximumAcceleration=HarrierReactionControl::maximumPilotRate*HarrierReactionControl::referenceHz;
constexpr double supportFraction=.95;
constexpr double maximumManagedReactionShare=.35;
constexpr double recoveryReactionShare=.08;

inline bool finite(const Vector3D& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline Vector3D rotationError(const QuarternionD& current,const QuarternionD& reference)
{
    const auto error=~current*reference;
    const auto shortest=error.n<0 ? -error.v : error.v;
    const double length=shortest.Magnitude();
    return length>1.e-12 ? shortest*(2*std::atan2(length,std::abs(error.n))/length) : shortest*2.;
}

inline QuarternionD rotation(const Vector3D& angle)
{
    const double length=angle.Magnitude();
    const auto v=angle*(length>1.e-12 ? std::sin(length*.5)/length : .5);
    return {std::cos(length*.5),v.x,v.y,v.z};
}

struct Output
{
    QuarternionD attitude=QuarternionD::Q0(), reference=QuarternionD::Q0();
    Vector3D error, commandedRate, acceleration, neutral;
    double blend=0, managementBlend=0;
    bool captured=false;
};

class Controller
{
public:
    void reset() { _output={}; _holdBlend=0; _previousMix={}; }
    // The next step captures the current pose if inner attitude hold
    // remains selected. Keep the rate and management engagement ramps.
    void releaseOuterReference() { _output.captured=false; _previousMix={}; }
    const Output& output() const { return _output; }

    const Output& step(Mode mode,bool manage,bool available,QuarternionD attitude,
                       const Vector3D& rates,const Vector3D& pilot,double dt,const QuarternionD* outerReference=nullptr)
    {
        const double norm=attitude.Magnitude();
        if (!std::isfinite(norm) || norm<.5 || !finite(rates) || !finite(pilot) || !std::isfinite(dt))
        {
            reset();
            return _output;
        }
        attitude/=norm;
        const double delta=std::clamp(dt/blendSeconds,0.,1.);
        const auto approach=[delta](double value,bool enable) {
            return std::clamp(value+(enable ? delta : -delta),0.,1.);
        };
        _output.blend=approach(_output.blend,mode!=Mode::Stage5);
        _output.managementBlend=approach(_output.managementBlend,manage && mode!=Mode::Stage5);
        _output.attitude=attitude;

        // Each deflected axis follows the current pose. Centred axes retain
        // their captured short-arc, body-frame rotation error.
        const bool hold=mode==Mode::Attitude && available;
        _holdBlend=available ? approach(_holdBlend,hold) : 0.;
        const bool retain=available && (hold || _holdBlend>0.);
        if (retain && outerReference)
        {
            _output.reference=*outerReference;
            _output.captured=true;
        }
        auto error=retain && _output.captured ? rotationError(attitude,_output.reference) : Vector3D{};
        const auto pilotMix=[](double p) {
            const double u=std::clamp((std::abs(p)-.05)/.05,0.,1.);
            return u*u*(3.-2.*u);
        };
        const Vector3D mix{pilotMix(pilot.x),pilotMix(pilot.y),pilotMix(pilot.z)};
        const auto release=[dt](double error,double mix,double previous) {
            return mix>=1 || (mix==0 && previous>0) ? 0. : error*std::exp(-std::max(dt,0.)*mix/.12);
        };
        const bool recapture=mix.x+mix.y+mix.z+_previousMix.x+_previousMix.y+_previousMix.z>0.;
        error={release(error.x,mix.x,_previousMix.x),release(error.y,mix.y,_previousMix.y),
               release(error.z,mix.z,_previousMix.z)};
        _previousMix=mix;
        _output.neutral={mix.x==0?1.:0.,mix.y==0?1.:0.,mix.z==0?1.:0.};
        _output.captured=retain;
        // Keep an exact quaternion on fully centred steps. Reconstruct only
        // when the pilot replaces an axis of the reference.
        if (!retain || error==Vector3D{} || recapture)
            _output.reference=attitude*rotation(error);
        _output.error=error;

        using HarrierReactionControl::maximumPilotRate;
        const auto command=[this](double p,double mix,double error) {
            return std::clamp(p,-1.,1.)*maximumPilotRate*mix+
                   std::clamp(holdGain*error,-maximumPilotRate,maximumPilotRate)*(1.-mix)*_holdBlend;
        };
        _output.commandedRate={command(pilot.x,mix.x,error.x),command(pilot.y,mix.y,error.y),
                               command(pilot.z,mix.z,error.z)};
        const auto accel=[](double diff,double gain) {
            return std::clamp(diff*gain,-maximumAcceleration,maximumAcceleration);
        };
        const auto diff=_output.commandedRate-rates;
        _output.acceleration={accel(diff.x,6.),accel(diff.y,5.),accel(diff.z,5.)};
        return _output;
    }

private:
    Output _output;
    double _holdBlend=0;
    Vector3D _previousMix;
};

// Project each propulsion channel on local up before deciding which
// requests the shared scalar budget can afford.
inline double managedScale(double normalScale,double demand,double available,
                           double unbledSupport,double supportLoss,double weight)
{
    if (demand<=0) return normalScale;
    const double capped=std::min(normalScale,maximumManagedReactionShare*available/demand);
    if (supportLoss<=0) return capped;
    const double headroom=std::max(0.,unbledSupport-supportFraction*weight)/supportLoss;
    // When the support target is infeasible, retain a small common share
    // for attitude recovery instead of removing all control authority.
    return std::min(capped,std::max(headroom,recoveryReactionShare*available/demand));
}
}
