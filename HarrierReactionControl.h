#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace HarrierReactionControl
{
constexpr double referenceHz=60.0;
constexpr double pilotDeadband=.05;
constexpr double fullPilotBlend=.10;
constexpr double speedLimitMps=50.0;
constexpr double maximumPilotRate=.06981317007977318; // Existing 4 degrees/s request.

enum Element : std::size_t { LeftWing, RightWing, FrontPitch, RearPitch, RearYaw, Count };

struct AxisDemand
{
    double acceleration=0;
    double neutralDamping=0;
};

inline AxisDemand demand(double pilot,double rate,double neutralGain,double neutralLimit)
{
    if (!std::isfinite(pilot) || !std::isfinite(rate))
        return {};
    pilot=std::clamp(pilot,-1.0,1.0);
    const double target=pilot*maximumPilotRate;
    const double sign=std::copysign(1.0,target);
    const double blend=std::clamp((std::abs(pilot)-pilotDeadband)/(fullPilotBlend-pilotDeadband),0.0,1.0);
    // The previous impulse gains are referenced to the existing 60 Hz
    // calibration. This demand is acceleration, independent of step size.
    const double neutral=-std::clamp(rate*neutralGain,-neutralLimit,neutralLimit)*(1.0-blend);
    const double active=sign*std::clamp((target-rate)*sign,0.0,std::abs(target))*referenceHz*blend;
    return {neutral+active,neutral};
}

inline double speedGate(double speedMps)
{
    if (!std::isfinite(speedMps))
        return 0.;
    const auto remaining=std::clamp(1.-speedMps/speedLimitMps,0.,1.);
    return remaining*remaining;
}

inline double budgetScale(double available,double requested)
{
    return requested>0. ? std::clamp(available/requested,0.,1.) : 1.;
}
}
