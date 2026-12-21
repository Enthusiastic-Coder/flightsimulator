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
}
