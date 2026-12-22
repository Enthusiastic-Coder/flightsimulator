#pragma once

#include <algorithm>
#include <cmath>

namespace A320CleanAerodynamics
{
// Source calibration switches and reference inputs. The half-chord sweeps
// come from the current .body planform; these are simulator estimates.
inline constexpr bool enabled = true;
inline constexpr double pi = 3.14159265358979323846;
inline constexpr double radians = pi / 180.0;
inline constexpr double wingSpanMetres = 34.32;
inline constexpr double wingHalfChordSweepDeg = 19.73;
inline constexpr double tailHalfChordSweepDeg = 25.51;
inline constexpr double finHalfChordSweepDeg = 29.35;
inline constexpr double maxAttachedMach = 0.78;
inline constexpr double aircraftZeroLiftDrag = 0.018; // OpenAP A320 clean polar.

struct LiftModel
{
    double aspectRatio, sweepDeg, sectionSlopePerRad, sourceSlopePerDeg, sourcePeak, peakLimit;
};

inline double attachedSlope(const LiftModel& model, double mach)
{
    // Swept Helmbold approximation (NACA TN 3911, Appendix A).
    // It applies to attached flow only, with the Mach input capped here.
    const double limited = std::clamp(mach, 0.0, maxAttachedMach);
    const double secant = 1.0 / std::cos(model.sweepDeg * radians);
    const double ar = model.aspectRatio;
    const double a = model.sectionSlopePerRad / pi;
    return radians * model.sectionSlopePerRad * ar /
        (a + std::sqrt(ar * ar * (secant * secant - limited * limited) + a * a));
}

inline double liftCoefficient(const LiftModel& model, double sectionCl, double mach)
{
    // Preserve the source zero-lift crossing and AOA of its peak. Blend
    // from the estimated attached-flow slope to a bounded low-speed peak.
    const double fraction = std::min(std::abs(sectionCl) / model.sourcePeak, 1.0);
    const double attachedScale = attachedSlope(model, 0) / model.sourceSlopePerDeg;
    const double peakScale = model.peakLimit / model.sourcePeak;
    // A quartic blend preserves the near-zero slope and concentrates the
    // transition to the source stall shape at larger section lift.
    const double blend = fraction * fraction * fraction * fraction;
    const double lowSpeedCl = std::copysign(model.sourcePeak * fraction, sectionCl) *
        (attachedScale + (peakScale - attachedScale) * blend);
    const double peakFraction = std::min(std::abs(lowSpeedCl) / model.peakLimit, 1.0);
    // Fade attached-flow amplification towards the peak, retaining a
    // Mach-independent bound. This does not model buffet or shock stall.
    const double growth = attachedSlope(model, mach) / attachedSlope(model, 0) - 1.0;
    return std::clamp(lowSpeedCl * (1.0 + growth * (1.0 - peakFraction * peakFraction)),
                      -model.peakLimit, model.peakLimit);
}
}
