#include "FlightEnvelopeSpeeds.h"
#include "A380HighLiftAerodynamics.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace
{
// Airbus A380 Flight Deck & Systems Briefing STL 945.1380/05, pp. 1.5–1.6.
// Airspeed display rules: Airbus A380 FCOM DSC-22-27-10.
constexpr double vmo = 340, mmo = 0.89, vle = 250, mle = 0.55;
struct Configuration { double flap, slat, limit; };
constexpr std::array<Configuration, 6> configurations{{
    {0, 0, vmo}, {0, 20, 263}, {8, 20, 222}, {17, 20, 220}, {26, 23, 196}, {33, 23, 182}
}};
constexpr std::array<double, 4> nextVfe{
    configurations[1].limit, configurations[3].limit, configurations[4].limit, configurations[5].limit
};
constexpr double fl200PressurePa = 46563.2;

// Area-weighted wing-only reduction of BAAirbusA380.body and A380.afl.
// Areas are chord-projected, derived from the three trapezoids per side.
constexpr double referenceAreaM2 = 845, modelWingAreaM2 = 927.2;
constexpr double flapAreaFraction = 0.6112, slatAreaFraction = 0.6140;
constexpr double meanIncidenceDeg = 4.33, sectionLiftSlope = 0.113;
constexpr double sectionLiftAtZero = 0.28, sectionPeakLift = 1.65;
constexpr double finiteWingDivisor = 3.14159265358979323846 * 7.01 * 0.745;
constexpr double profileCd0 = 0.005, profileDragK = 0.0015;
// Equivalent flat-plate area for body, nacelles and tail. Engineering
// estimate from about 1800 m² of wetted area and effective Cf = 0.0035.
constexpr double nonWingDragAreaM2 = 6.3;
constexpr double vlsFactor = 1.23;

// Simulator-only body AoA margins below the estimated stall. These are
// configurable calibration values independent of the A320 schedules.
constexpr double alphaProtMarginDeg = 3.5, alphaMaxMarginDeg = 1.5;
constexpr double alphaMinimumCas = 75, alphaFilterSeconds = 0.35;

struct LiftEstimate { double peakCoefficient, zeroLiftDeg, stallDeg; };

LiftEstimate estimateLift(double flap, double slat)
{
    constexpr double radiansPerDegree = 0.017453292519943295;
    using namespace A380HighLiftAerodynamics;
    const double f = flapAreaFraction * std::sin(std::clamp(flap, 0.0, configurations.back().flap) * radiansPerDegree) /
        std::sin(configurations.back().flap * radiansPerDegree);
    const double s = slatAreaFraction * std::sin(std::clamp(slat, 0.0, configurations.back().slat) * radiansPerDegree) /
        std::sin(configurations.back().slat * radiansPerDegree);
    const double liftIncrement = flapLiftAtFull * f + slatLiftAtFull * s;
    const double sectionPeak = sectionPeakLift + liftIncrement;
    return {modelWingAreaM2 / referenceAreaM2 * sectionPeak / (1.0 + sectionPeak / finiteWingDivisor),
            -(sectionLiftAtZero + liftIncrement) / sectionLiftSlope - meanIncidenceDeg,
            cleanStallDegrees + flapStallShift * f + slatStallShift * s - meanIncidenceDeg};
}

// Select the first detent that encompasses BOTH angles. This retains the
// more restrictive limit during retraction and during CONF 1+F auto-retraction.
std::size_t physicalConfiguration(double flap, double slat)
{
    constexpr double toleranceDegrees = 1e-6;
    for (std::size_t index = 0; index + 1 < configurations.size(); ++index)
        if (flap <= configurations[index].flap + toleranceDegrees &&
            slat <= configurations[index].slat + toleranceDegrees)
            return index;
    return configurations.size() - 1;
}
}

std::optional<FlightEnvelope::Reading> A380FlightEnvelope::calculate(
    const FlightEnvelope::State& state, const FlightEnvelope::Reading* previous, double dt)
{
    const auto cas = FlightEnvelope::calibratedKnots(state.mach, state.pressurePa);
    if (!cas || !FlightEnvelope::valid(state) || state.configuration >= static_cast<int>(configurations.size()))
        return std::nullopt;

    const auto lift = estimateLift(state.flapDeg, state.slatDeg);
    const auto stall = FlightEnvelope::liftSpeed(state, referenceAreaM2, lift.peakCoefficient);
    if (!stall)
        return std::nullopt;

    FlightEnvelope::Reading result;
    result.lever = state.lever;
    result.configuration = state.configuration;
    result.flapDeg = state.flapDeg;
    result.slatDeg = state.slatDeg;
    result.casKnots = *cas;
    result.mach = state.mach;
    result.stallKnots = *stall;
    result.vlsKnots = vlsFactor * *stall;
    result.zeroLiftDeg = lift.zeroLiftDeg;
    result.alphaProtDeg = lift.stallDeg - alphaProtMarginDeg;
    result.alphaMaxDeg = lift.stallDeg - alphaMaxMarginDeg;
    if (std::isfinite(state.aoaDeg))
        result.aoaDeg = state.aoaDeg;

    const std::size_t selected = state.lever == 0 ? 0 : state.lever == 1 ? (state.configuration == 2 ? 2 : 1)
                                                                     : state.lever + 1;
    const auto current = std::max(selected, physicalConfiguration(state.flapDeg, state.slatDeg));
    const double flapLimit = configurations[current].limit;
    if (current != 0)
        result.currentFlapLimitKnots = flapLimit;
    result.vmaxKnots = FlightEnvelope::maximumSpeed(state, vmo, mmo, vle, mle, flapLimit);

    auto& tape = result.tape;
    if (state.airborne)
    {
        tape.maximumKnots = result.vmaxKnots;
        tape.lowestKnots = result.vlsKnots;
        if (state.lever < 4 && state.pressurePa > fl200PressurePa)
            tape.nextFlapKnots = nextVfe[state.lever];

        using Manoeuvre = SpeedTapeEnvelope::Manoeuvre;
        if (state.lever == 0)
        {
            const double cd0 = profileCd0 + nonWingDragAreaM2 / modelWingAreaM2;
            const double bestGlideCl = modelWingAreaM2 / referenceAreaM2 *
                std::sqrt(cd0 / (profileDragK + 1.0 / finiteWingDivisor));
            tape.manoeuvre = Manoeuvre::GreenDot;
            tape.manoeuvreKnots = FlightEnvelope::liftSpeed(state, referenceAreaM2, bestGlideCl);
        }
        else if (state.lever <= 3)
        {
            const auto& reference = configurations[state.lever == 1 ? 0 : selected];
            const auto referenceStall = FlightEnvelope::liftSpeed(state, referenceAreaM2,
                estimateLift(reference.flap, reference.slat).peakCoefficient);
            tape.manoeuvre = state.lever == 1 ? Manoeuvre::Slat : Manoeuvre::Flap;
            if (referenceStall)
            {
                // Approach-branch multipliers and upper caps. No VMCL model is available.
                constexpr std::array<double, 3> factor{1.21, 1.44, 1.32};
                tape.manoeuvreKnots = std::min(*referenceStall * factor[state.lever - 1], nextVfe[state.lever] - 5.0);
            }
        }
    }

    FlightEnvelope::setAlphaSpeeds(state, result, lift.stallDeg, alphaMinimumCas, alphaFilterSeconds, previous, dt);
    return result;
}
