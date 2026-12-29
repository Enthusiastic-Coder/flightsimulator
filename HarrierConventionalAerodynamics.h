#pragma once

#include "HarrierProfileDrag.h"
#include "SweptWingAerodynamics.h"

namespace HarrierConventionalAerodynamics
{
// Nominal projected body geometry, measured by the Stage 2 audit.
inline constexpr double referenceArea = 19.6646560388;
inline constexpr double referenceSpan = 8.7321672440;
inline constexpr double referenceChord = 2.6396799073;
inline double smoothTransition(double value,double start,double finish)
{
    const double t=std::clamp((value-start)/(finish-start),0.,1.);
    return t*t*(3-2*t);
}

inline double incidence(double chordSpeed,double normalSpeed)
{
    return std::hypot(chordSpeed,normalSpeed)>1.e-8
        ? std::atan2(-normalSpeed,chordSpeed)/SweptWingAerodynamics::radians : 0.;
}

inline double circulationWeight(double alpha)
{
    return 1-smoothTransition(std::abs(alpha),13,28);
}

struct Surface
{
    SweptWingAerodynamics::LiftModel lift;
    double efficiency;
    double zeroIncidenceDrag;
    double normalIncidenceDrag;
};

struct Coefficients { double cl,cd,cm; };

inline Coefficients coefficients(const Surface& surface,Coefficients source,double alpha,double mach,
                                 double flapAngle,double flapChord)
{
    const double angle=alpha*SweptWingAerodynamics::radians;
    const double sine=std::sin(angle), cosine=std::cos(angle);
    const double attached=circulationWeight(alpha);
    const double interference=1-smoothTransition(std::abs(alpha),20,45);
    const auto& model=surface.lift;
    const double slope=SweptWingAerodynamics::attachedSlope(model,mach);
    const double sectionScale=SweptWingAerodynamics::pi*model.aspectRatio*surface.efficiency;
    const double sourcePeak=std::min(1.,std::abs(source.cl)/model.sourcePeak);
    const double taper=sourcePeak*sourcePeak;
    const double sectionCl=source.cl*(slope/model.sourceSlopePerDeg)*(1-taper)
        + source.cl/(1+std::abs(source.cl)/sectionScale)*taper;

    double flapLift=0, flapDrag=0, flapMoment=0;
    if (flapChord>0 && flapAngle!=0)
    {
        const double theta=std::acos(2*flapChord-1);
        const double effectiveness=(SweptWingAerodynamics::pi-theta+std::sin(theta))/SweptWingAerodynamics::pi;
        const double delta=flapAngle*SweptWingAerodynamics::radians;
        const double effectiveDelta=std::sin(delta)*std::cos(delta);
        flapLift=(slope/SweptWingAerodynamics::radians)*effectiveness*effectiveDelta;
        flapDrag=surface.normalIncidenceDrag*flapChord*std::sin(delta)*std::sin(delta)*cosine*cosine;
        flapMoment=.25*effectiveDelta*(std::sin(2*theta)-2*std::sin(theta));
    }

    // Retain authored near-incidence drag and its Stage 1 transformation.
    // In separated flow the finite plate supplies lift and pressure drag.
    const double separatedLift=surface.normalIncidenceDrag*sine*cosine;
    const double separatedDrag=surface.zeroIncidenceDrag+
        (surface.normalIncidenceDrag-surface.zeroIncidenceDrag)*sine*sine;
    const double profile=interference*source.cd+(1-interference)*separatedDrag+flapDrag;
    return {
        attached*(sectionCl+flapLift)+(1-attached)*separatedLift,
        HarrierProfileDrag::coefficient(profile,sectionScale,mach),
        attached*(source.cm+flapMoment)
    };
}
}
