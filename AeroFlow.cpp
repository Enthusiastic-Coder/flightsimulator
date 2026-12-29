#include "stdafx.h"
#include "AeroFlow.h"
#include "AerodynamicDiagnostics.h"
#include <limits>
#include "SR22Reference.h"
#include "A380CleanAerodynamics.h"
#include "A320CleanAerodynamics.h"
#include "A320HighLiftReference.h"
#include "HarrierConventionalAerodynamics.h"

#include <algorithm>
#include <cmath>

namespace AeroFlow
{
References references(Aircraft type)
{
    // Chords are the nominal projected simulator-wing MACs measured by
    // FlightCalibration::projectedMac in the accepted mass-properties audit.
    switch (type)
    {
    case Aircraft::A320: return {A320HighLiftReference::referenceAreaM2,A320CleanAerodynamics::wingSpanMetres,4.1733285952,37.57};
    case Aircraft::A380: return {A380CleanAerodynamics::referenceArea,A380CleanAerodynamics::span,13.2336256812,72.73};
    case Aircraft::SR22: return {SR22Reference::area,SR22Reference::span,1.2216291382,7.92};
    case Aircraft::Harrier: return {HarrierConventionalAerodynamics::referenceArea,
        HarrierConventionalAerodynamics::referenceSpan,HarrierConventionalAerodynamics::referenceChord,13.46};
    }
    return {};
}

std::optional<std::array<double,7>> coefficients(const Frame& frame,const Condition& c)
{
    const auto ref=references(c.aircraft);
    const double qS=.5*frame.density*c.speed*c.speed*ref.area;
    if (qS<=1.e-6) return {};
    const auto& force=frame.aerodynamicForce;
    const auto& moment=frame.aerodynamicMoment;
    const double alpha=DegreesToRadians(c.alpha),beta=DegreesToRadians(c.beta);
    const Vector3D along(std::sin(beta),-std::sin(alpha)*std::cos(beta),-std::cos(alpha)*std::cos(beta));
    const Vector3D up(0,std::cos(alpha),-std::sin(alpha));
    const double cl=(force*up)/qS, cd=-(force*along)/qS;
    return std::array<double,7>{cl,cd,moment.x/(qS*ref.chord),moment.z/(qS*ref.span),moment.y/(qS*ref.span),
        cd>1.e-6 ? cl/cd : std::numeric_limits<double>::quiet_NaN(), (force.x)/qS};
}

double updateRate(Quality quality)
{
    switch (quality)
    {
    case Quality::Low: return 10;
    case Quality::Medium: return 20;
    case Quality::High: return 30;
    }
    return 10;
}

bool finite(const Vector3D& v)
{
    return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);
}

FieldSample sample(const Frame& frame,const Vector3D& point,double seconds)
{
    if (!frame.ambientAvailable || !finite(point) || !std::isfinite(seconds))
        return {};
    const auto radius=point-frame.cg;
    const auto world=frame.worldCG+QVRotate(frame.bodyToWorld,radius);
    const auto wind=frame.recorded ? Atmosphere::Sample{frame.recordedAmbient} : frame.atmosphere.sample(world,seconds);
    const auto ambient=QVRotate(~frame.bodyToWorld,wind.total());
    const auto incoming=ambient-frame.velocity-(frame.rates^radius);
    return {incoming,ambient,QVRotate(~frame.bodyToWorld,wind.turbulence),wind.valid&&finite(incoming)};
}

Vector3D midpoint(const Vector3D& point,const Vector3D& a,const Vector3D& b,double step,bool streamline)
{
    if (!finite(point)||!finite(a)||!finite(b)||!std::isfinite(step)||step<0)
        return point;
    if (streamline && (a.Magnitude()<.01 || b.Magnitude()<.01))
        return point;
    return point+(streamline ? b.Unit() : b)*step;
}
}
