#pragma once

#include "A320HighLiftReference.h"
#include <algorithm>
#include <cmath>

namespace A320HighLiftAerodynamics
{
struct SpanBand { double start, end; };
// Absolute body X, in metres. Flap stations follow the .body control
// boundaries. Slat coverage is an estimate between root clearance and
// the outboard tip region because the imported mesh has no slat boundaries.
inline constexpr SpanBand flapInboard{2.24, 6.33}, flapOutboard{6.36, 13.39};
inline constexpr SpanBand slats{2.24, 16.49};
inline constexpr double radians = 0.017453292519943295;
inline constexpr double cleanSectionPeakAoA = 11.0; // Source a320.afl.
inline constexpr double flapChordFraction = 0.176, flapAreaFraction = 0.17; // OpenAP A320.
inline constexpr double flapDragFactor = 0.90; // OpenAP / McCormick.

inline double coverage(SpanBand band, double low, double high)
{
    return high > low
        ? std::max(0.0, std::min(high, band.end) - std::max(low, band.start)) / (high - low)
        : 0.0;
}

struct Effect
{
    double cleanLookupAoA, lift, profileDrag, moment;
};

inline Effect evaluate(double aoa, double flapDeg, double slatDeg,
                       double flapCoverage, double slatCoverage,
                       double attachedSlopePerDeg, double dragAreaScale, bool projected=false)
{
    using namespace A320HighLiftReference;
    const double flap = flapCoverage * std::clamp(flapDeg, 0.0, configurations.back().flapDeg);
    const double slat = slatCoverage * std::clamp(slatDeg, 0.0, configurations.back().slatDeg);
    if (flap <= 0 && slat <= 0)
        return {aoa, 0, 0, 0};

    // Use the previous low-speed reference's slat-only stall shift and
    // FULL net shift as estimates for separate leading/trailing-edge effects.
    constexpr auto clean = configurations[0];
    constexpr auto slatsOnly = configurations[1];
    constexpr auto full = configurations.back();
    constexpr double slatStallPerDeg = (slatsOnly.stallDeg - clean.stallDeg) / slatsOnly.slatDeg;
    constexpr double flapStallPerDeg =
        (full.stallDeg - clean.stallDeg - slatStallPerDeg * full.slatDeg) / full.flapDeg;
    const double stallShift = slat * slatStallPerDeg + flap * flapStallPerDeg;
    const double newPeak = cleanSectionPeakAoA + stallShift;
    const double mappedAoA = aoa >= newPeak ? aoa - stallShift
        : aoa > 0 ? aoa * cleanSectionPeakAoA / newPeak : aoa;
    const double attached = 1.0 - smooth((mappedAoA - cleanSectionPeakAoA) / (45.0 - cleanSectionPeakAoA))
                                - smooth((-mappedAoA - 15.0) / 30.0);

    // Thin-airfoil plain-flap effectiveness and quarter-chord moment arm.
    // A slotted Fowler flap is approximated here without a resolved gap.
    const double hinge = std::acos(2.0 * flapChordFraction - 1.0);
    const double sinHinge = std::sin(hinge);
    const double effectiveness = (3.14159265358979323846 - hinge + sinHinge) / 3.14159265358979323846;
    const double momentArm = sinHinge * (1.0 - std::cos(hinge)) /
        (4.0 * (3.14159265358979323846 - hinge + sinHinge));
    const double flapLift = attached * attachedSlopePerDeg * effectiveness *
        (projected ? flapCoverage * std::sin(std::clamp(flapDeg,0.,full.flapDeg)*radians)/radians : flap);
    const double slatLift = attached * (slat / slatsOnly.slatDeg) *
        (attachedSlopePerDeg * (clean.zeroLiftDeg - slatsOnly.zeroLiftDeg) +
         (slatsOnly.clMax - clean.clMax) * smooth(mappedAoA / cleanSectionPeakAoA));
    const double flapSin = std::sin(std::clamp(flapDeg, 0.0, full.flapDeg) * radians);
    const double profile = dragAreaScale * flapCoverage * flapDragFactor *
        std::pow(flapChordFraction, 1.38) * flapAreaFraction * flapSin * flapSin;
    return {mappedAoA, flapLift + slatLift, profile, -flapLift * momentArm};
}
}
