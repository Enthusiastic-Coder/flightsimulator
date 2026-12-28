#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace A380Ailerons
{
inline constexpr double physicalLimit=25, actuatorRate=80;
inline constexpr std::size_t surfacesPerWing=3;
// Unequal 2:3:4 proportions estimated from the Airbus scale planform.
inline constexpr std::array<double,4> hingeFraction{0.,2./9.,5./9.,1.};
inline constexpr std::array<double,2> aerodynamicCuts{27.67+7.53*hingeFraction[1],27.67+7.53*hingeFraction[2]};
using WingValues=std::array<double,surfacesPerWing>;

struct Limits
{
    double left=physicalLimit, right=physicalLimit, differential=0;
    double virtualTravel() const { return .5*(left+right); }
};

struct Allocation
{
    double left, right;
    bool leftLimited, rightLimited;
};

inline double transition(double value,double begin,double end)
{
    const auto t=std::clamp((value-begin)/(end-begin),0.,1.);
    return t*t*(3-2*t);
}

inline Limits schedule(double cas,double mach,double qbar,double flap,double slat)
{
    if (!std::isfinite(cas) || !std::isfinite(mach) || !std::isfinite(qbar) ||
        !std::isfinite(flap) || !std::isfinite(slat) || cas<=0 || mach<=0 || qbar<=0)
        return {};
    const double exposure=std::max({transition(cas,220,320),transition(mach,.54,.83),
                                    transition(qbar,8000,15000)});
    const double deployed=transition(std::max(flap/33,slat/23),.12,.85);
    const double limit=physicalLimit-7*exposure*(1-.25*deployed);
    // The authored pair covers only the outer span. Keep a modest bias
    // toward the upgoing surface; the physical deflection sign is down-positive.
    return {limit,limit,.12-.07*exposure+.03*deployed};
}

inline Allocation allocate(double request,const Limits& limits)
{
    const auto halfDifference=std::isfinite(request) ?
        std::clamp(request,-limits.virtualTravel(),limits.virtualTravel()) : 0.;
    const auto common=std::clamp(-limits.differential*std::abs(halfDifference),
        std::max(-limits.left-halfDifference,-limits.right+halfDifference),
        std::min(limits.left-halfDifference,limits.right+halfDifference));
    const double left=common+halfDifference, right=common-halfDifference;
    return {left,right,std::abs(left)>=limits.left-1.e-6,std::abs(right)>=limits.right-1.e-6};
}

struct WingAllocation
{
    WingValues target{}, limit{};
};

inline WingAllocation distribute(double target,double travel,const WingValues& effectiveness)
{
    WingAllocation answer;
    if (!std::isfinite(target) || !std::isfinite(travel) || travel<=0)
        return answer;
    const double exposure=std::clamp((physicalLimit-travel)/7.,0.,1.);
    const WingValues preference{1.04+.19*exposure,1.02+.03*exposure,.96-.24*exposure};
    answer.limit={std::min(physicalLimit,travel+3*exposure),travel,travel-3*exposure};
    double capacity=0, weightedPreference=0, weight=0;
    for (std::size_t i=0;i<surfacesPerWing;++i)
    {
        capacity+=effectiveness[i]*answer.limit[i];
        weightedPreference+=effectiveness[i]*preference[i];
        weight+=effectiveness[i];
    }
    if (weight<=0 || weightedPreference<=0)
        return answer;
    const double desired=std::min(std::abs(target)*weight,capacity);
    double delivered=0;
    for (std::size_t i=0;i<surfacesPerWing;++i)
    {
        answer.target[i]=std::min(answer.limit[i],desired*preference[i]/weightedPreference);
        delivered+=effectiveness[i]*answer.target[i];
    }
    const double headroom=capacity-delivered;
    const double redistribute=headroom>0 ? std::clamp((desired-delivered)/headroom,0.,1.) : 0.;
    for (std::size_t i=0;i<surfacesPerWing;++i)
        answer.target[i]=std::copysign(answer.target[i]+redistribute*(answer.limit[i]-answer.target[i]),target);
    return answer;
}
}
