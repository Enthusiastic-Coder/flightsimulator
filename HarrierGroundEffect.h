#pragma once

#include <algorithm>
#include <cmath>
#include <jibbs/vector/vector3.h>

namespace HarrierGroundEffect
{
struct Surface
{
    double clearance=0, reduction=0;
    bool valid=false;
};

struct WingLoad
{
    Surface surface;
    Vector3D force, moment;
    double removedDrag=0;
};

inline double smoothBlend(double from,double to,double value)
{
    const double t=std::clamp((value-from)/(to-from),0.,1.);
    return t*t*(3.-2.*t);
}

inline double inducedDragReduction(double clearance,double span)
{
    if (!(std::isfinite(clearance) && clearance>0. && span>0. && std::isfinite(span)))
        return 0.;
    const double h=clearance/span;
    // Generic constant-lift examples from FAA PHAK chapter 5.
    // Use smooth interpolation and a conservative lower-height bound.
    const double fraction=h<.25 ? .476+(.235-.476)*smoothBlend(.1,.25,h) :
        h<1. ? .235+(.014-.235)*smoothBlend(.25,1.,h) :
               .014*(1.-smoothBlend(1.,1.1,h));
    // The simple model is undefined for a wing penetrating the terrain.
    return fraction*smoothBlend(0.,.05,h);
}
}
