#pragma once

#include <algorithm>
#include <cmath>

namespace A380Ailerons
{
inline constexpr double physicalLimit=25, actuatorRate=80;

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
}
