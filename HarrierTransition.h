#pragma once

#include "HarrierAssistance.h"

namespace HarrierTransition
{
enum class Mode { Off, Manual, Conventional, Transition, Vectored, HoverReady, Hover };

inline const char* modeLabel(Mode mode)
{
    switch (mode)
    {
    case Mode::Off: return "OFF";
    case Mode::Manual: return "MANUAL";
    case Mode::Conventional: return "CONV";
    case Mode::Transition: return "TRANS";
    case Mode::Vectored: return "VTOL";
    case Mode::HoverReady: return "HOVER READY";
    case Mode::Hover: return "HOVER";
    }
    return "OFF";
}

struct Axis
{
    double aerodynamic=0, reaction=0, weight=0, surface=0, bleed=0, achievable=0;
};

// Capacities describe the requested direction. A single moment is split
// across both controls, including when one of the controls saturates.
inline Axis allocate(double demand,double gain,double travel,double reactionCapacity)
{
    Axis out;
    if (!std::isfinite(demand) || !std::isfinite(gain) || !std::isfinite(travel) ||
        !std::isfinite(reactionCapacity))
        return out;
    travel=std::max(0.,travel);
    out.aerodynamic=std::abs(gain)*travel;
    out.reaction=std::max(0.,reactionCapacity);
    const double capacity=out.aerodynamic+out.reaction;
    out.achievable=std::clamp(demand,-capacity,capacity);
    if (capacity>0.)
    {
        out.weight=out.reaction/capacity;
        const double aerodynamic=out.achievable*(out.aerodynamic/capacity);
        out.surface=gain!=0. ? std::clamp(aerodynamic/gain,-travel,travel) : 0.;
        out.bleed=out.achievable*out.weight;
    }
    return out;
}

struct State
{
    Mode mode=Mode::Off;
    bool limited=false, hoverReady=false, ground=false;
    double engagement=0, dynamicPressure=0, verticalMargin=0;
    Vector3D aerodynamic, reaction, weight, requested, allocated, delivered, unmet;
    Vector3D surfaceTarget, surfaceActual;
};

// Optional timing sink used by the isolated calibration harness.
struct Timing
{
    double authorityUs=0, blendUs=0, attitudeUs=0, reactionUs=0;
};

inline double smooth(double low,double high,double value)
{
    const double x=std::clamp((value-low)/(high-low),0.,1.);
    return x*x*(3.-2.*x);
}
}
