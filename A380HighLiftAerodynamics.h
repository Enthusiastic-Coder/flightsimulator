#pragma once

#include <algorithm>
#include <cmath>

namespace A380HighLiftAerodynamics
{
struct SpanRange { double root, tip; };

// Mirrored body X stations in metres, from face-referenced bounds of the
// Tracker A380 LOD 0 flap and leading-edge meshes. Alignment changes Y and Z only.
inline constexpr SpanRange flaps{4.36, 26.28};
inline constexpr SpanRange leadingEdge[]{{5.16, 13.23}, {15.93, 24.54}, {27.06, 36.10}};

struct Strip
{
    double root, tip;
    double rootChord, tipChord;

    double coverage(SpanRange device) const
    {
        const double start = std::max(root, device.root);
        const double end = std::min(tip, device.tip);
        if (end <= start || rootChord + tipChord <= 0)
            return 0;
        const double span = tip - root;
        const double localChordSum = 2 * rootChord + (tipChord - rootChord) * ((start - root) + (end - root)) / span;
        return (end - start) * localChordSum / (span * (rootChord + tipChord));
    }
};

// The clean stall comes from A380.afl. All increments below are sectional
// engineering estimates. Coverage weights the strip response, not the chord
// fraction of the flap itself. No extra panels or forces are created.
inline constexpr double cleanStallDegrees = 16;
inline constexpr double flapLiftAtFull = 0.86;
inline constexpr double slatLiftAtFull = 0.12;
inline constexpr double flapStallShift = -2.5;
inline constexpr double slatStallShift = 7.5;
inline constexpr double flapProfileDragAtFull = 0.087;
inline constexpr double slatProfileDragAtFull = 0.010;
inline constexpr double flapCmAtFull = -0.19;
inline constexpr double slatCmAtFull = -0.015;

inline double smoothRamp(double value, double start, double end)
{
    const double t = std::clamp((value - start) / (end - start), 0.0, 1.0);
    return t * t * (3 - 2 * t);
}

template<class CleanLift>
void apply(double aoa, double flapDegrees, double slatDegrees, const Strip& strip,
           const CleanLift& cleanLift, double& cl, double& cd, double& cm)
{
    if ((flapDegrees <= 0 && slatDegrees <= 0) || aoa <= -26 || aoa >= 42)
        return;
    constexpr double radians = 0.017453292519943295;
    const double flap = std::sin(radians * std::clamp(flapDegrees, 0.0, 33.0)) / std::sin(radians * 33);
    const double slat = std::sin(radians * std::clamp(slatDegrees, 0.0, 23.0)) / std::sin(radians * 23);
    const double flapCoverage = strip.coverage(flaps);
    double slatCoverage = 0;
    for (const auto& range : leadingEdge)
        slatCoverage += strip.coverage(range);
    const double f = flap * flapCoverage;
    const double s = slat * slatCoverage;
    if (f == 0 && s == 0)
        return;

    // Flap camber raises attached lift. Leading-edge deployment delays stall;
    // a smooth AoA remap keeps the original low-angle slope and post-stall polar.
    const double shift = flapStallShift * f + slatStallShift * s;
    const double stall = cleanStallDegrees + shift;
    const double mappedAoA = aoa - shift * smoothRamp(aoa, 6, stall);
    const double attached = smoothRamp(aoa, -26, -8) * (1 - smoothRamp(aoa, stall + 2, 42));
    const double shiftedLift = mappedAoA == aoa ? cl : cleanLift(mappedAoA);
    cl += attached * (shiftedLift - cl + flapLiftAtFull * f + slatLiftAtFull * s);
    cd += attached * (flapProfileDragAtFull * f * flap + slatProfileDragAtFull * s * slat);
    cm += attached * (flapCmAtFull * f + slatCmAtFull * s);
}

enum class Calibration { Stage2, Flap, Slat, Drag, Moment, Wake };

struct Device { SpanRange span; double chordFraction; };
// Mean neutral projected chord from cross sections through the Tracker
// LOD0 meshes, divided by the authored aerodynamic chord at each station.
inline constexpr Device trailingDevices[]{{{4.36,11.73},.211},{{11.805,26.28},.247}};
inline constexpr Device leadingDevices[]{{leadingEdge[0],.042},{leadingEdge[1],.066},{leadingEdge[2],.095}};
inline constexpr double flapEffectiveness = .65;
inline constexpr double flapStallAdvance = 2.0;
inline constexpr double slatStallDelay = 6.0;
inline constexpr double slatCamberFactor = .35;
inline constexpr double slottedFlapDrag = .9;
inline constexpr double slatPitchArm = .15;

struct Increments
{
    double flapLift=0, slatLift=0, flapDrag=0, slatDrag=0, flapMoment=0, slatMoment=0;
};

template<class CleanLift>
Increments revised(double aoa, double flapDegrees, double slatDegrees, const Strip& strip,
                   double cleanLift, double attachedSlope, const CleanLift& liftAt)
{
    if ((flapDegrees <= 0 && slatDegrees <= 0) || aoa <= -26 || aoa >= 42) return {};
    constexpr double pi=3.14159265358979323846, rad=pi/180;
    const double flapSin=std::sin(std::clamp(flapDegrees,0.0,33.0)*rad);
    const double slatSin=std::sin(std::clamp(slatDegrees,0.0,23.0)*rad);
    const double f=flapSin/std::sin(33*rad), s=slatSin/std::sin(23*rad);
    double flapCoverage=0, slatCoverage=0, flapCamber=0, slatCamber=0;
    Increments result;
    for (const auto& device:trailingDevices)
    {
        if (f==0) break;
        const double coverage=strip.coverage(device.span);
        if (coverage==0) continue;
        const double chord=device.chordFraction;
        const double hinge=std::acos(2*chord-1);
        const double effectiveness=(pi-hinge+std::sin(hinge))/pi;
        flapCoverage+=coverage;
        flapCamber+=coverage*attachedSlope*flapEffectiveness*effectiveness*flapSin/rad;
        result.flapDrag+=coverage*slottedFlapDrag*std::pow(chord,2.38)*flapSin*flapSin;
        result.flapMoment-=coverage*flapEffectiveness*flapSin*(2*std::sin(hinge)-std::sin(2*hinge))/4;
    }
    for (const auto& device:leadingDevices)
    {
        if (s==0) break;
        const double coverage=strip.coverage(device.span);
        slatCoverage+=coverage;
        slatCamber+=coverage*device.chordFraction*slatCamberFactor*s;
        result.slatDrag+=coverage*device.chordFraction*slatSin*slatSin;
    }
    const double flapShift=-flapStallAdvance*f*flapCoverage;
    const double slatShift=slatStallDelay*s*slatCoverage;
    const double shift=flapShift+slatShift;
    const double stall=cleanStallDegrees+shift;
    // Monotone angle mapping through attached flow. Device camber and the
    // shifted clean response fade smoothly after the peak.
    const double transition=smoothRamp(aoa,4,16);
    const double centre=aoa-flapShift*transition;
    const double flapShape=centre==aoa ? cleanLift : liftAt(centre);
    const double mapped=aoa-shift*transition;
    const double deployedShape=mapped==centre ? flapShape : liftAt(mapped);
    const double envelope=smoothRamp(aoa,-26,-8)*(1-smoothRamp(aoa,stall-2,stall+12));
    result.flapLift=envelope*(flapShape-cleanLift+flapCamber);
    // Leading-edge deployment delays separation without shifting the
    // attached lift branch to a higher incidence. Use the delayed curve
    // where it recovers lift lost on the earlier separated branch.
    const double recovery=smoothRamp(aoa,cleanStallDegrees-4,cleanStallDegrees+2)*
        std::max(0.0,deployedShape-flapShape);
    result.slatLift=envelope*(recovery+slatCamber);
    // Profile drag remains non-negative in the separated region. Clean
    // profile and the solver's induced drag supply the rest of the polar.
    const double presence=smoothRamp(aoa,-26,-8)*(1-smoothRamp(aoa,30,42));
    result.flapDrag*=presence;
    result.slatDrag*=presence;
    result.flapMoment*=envelope;
    result.slatMoment=slatPitchArm*slatCamber*envelope;
    return result;
}
}
