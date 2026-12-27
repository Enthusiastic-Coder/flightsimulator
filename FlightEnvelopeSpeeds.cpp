#include "FlightEnvelopeSpeeds.h"

#include <algorithm>
#include <cmath>

namespace
{
constexpr double knot = 1852.0 / 3600.0;
constexpr double seaLevelSoundSpeed = 340.293988;
constexpr double seaLevelPressure = 101325.0;
constexpr double gravity = 9.80665;
}

std::optional<double> FlightEnvelope::calibratedKnots(double mach, double staticPressurePa)
{
    if (!std::isfinite(mach) || mach < 0 || mach > 1 ||
        !std::isfinite(staticPressurePa) || staticPressurePa <= 0)
        return std::nullopt;
    const double impactRatio = staticPressurePa / seaLevelPressure *
        std::expm1(3.5 * std::log1p(0.2 * mach * mach));
    const double cas = seaLevelSoundSpeed / knot *
        std::sqrt(5.0 * std::expm1((2.0 / 7.0) * std::log1p(impactRatio)));
    return std::isfinite(cas) ? std::optional{cas} : std::nullopt;
}

bool FlightEnvelope::valid(const State& state)
{
    return std::isfinite(state.massKg) && state.massKg > 0 &&
        std::isfinite(state.densityKgM3) && state.densityKgM3 > 0 &&
        std::isfinite(state.soundSpeedMps) && state.soundSpeedMps > 0 &&
        std::isfinite(state.flapDeg) && std::isfinite(state.slatDeg) &&
        state.configuration >= 0 && state.lever >= 0 && state.lever <= 4;
}

std::optional<double> FlightEnvelope::liftSpeed(const State& state, double areaM2, double cl, double tasFactor)
{
    const double tas = std::sqrt(2.0 * state.massKg * gravity / (state.densityKgM3 * areaM2 * cl));
    return calibratedKnots(tasFactor * tas / state.soundSpeedMps, state.pressurePa);
}

double FlightEnvelope::maximumSpeed(const State& state, double vmo, double mmo, double vle, double mle, double flapLimit)
{
    double maximum = std::min({vmo, flapLimit, calibratedKnots(mmo, state.pressurePa).value_or(vmo)});
    if (state.gearOut)
        maximum = std::min({maximum, vle, calibratedKnots(mle, state.pressurePa).value_or(vle)});
    return maximum;
}

void FlightEnvelope::setAlphaSpeeds(const State& state, Reading& result, double stallDeg, double minimumCas,
                                   double filterSeconds, const Reading* previous, double dt)
{
    auto& tape = result.tape;
    tape.alphaAdvisory = state.alphaAdvisory;
    if (state.airborne && result.casKnots >= minimumCas && result.aoaDeg && *result.aoaDeg > result.zeroLiftDeg &&
        stallDeg > result.zeroLiftDeg && result.alphaMaxDeg > result.alphaProtDeg && result.alphaProtDeg > result.zeroLiftDeg)
    {
        // At the same load, q is inversely proportional to lift. Use the
        // local linear lift approximation about the zero-lift angle.
        // Stop extrapolating linear lift once the reference curve reaches stall.
        const double effectiveAoA = std::min(*result.aoaDeg, stallDeg);
        const auto estimate = [&](double threshold, std::optional<double> old) {
            const double targetMach = state.mach *
                std::sqrt((effectiveAoA - result.zeroLiftDeg) / (threshold - result.zeroLiftDeg));
            auto target = FlightEnvelope::calibratedKnots(targetMach, state.pressurePa);
            if (target && old && std::isfinite(dt))
                *target = *old + (*target - *old) * -std::expm1(-std::max(dt, 0.0) / filterSeconds);
            return target;
        };
        result.estimatedProtKnots = estimate(result.alphaProtDeg, previous ? previous->estimatedProtKnots : std::nullopt);
        result.estimatedMaxKnots = estimate(result.alphaMaxDeg, previous ? previous->estimatedMaxKnots : std::nullopt);
        if (tape.alphaAdvisory && result.estimatedProtKnots && result.estimatedMaxKnots)
        {
            tape.alphaProtKnots = result.estimatedProtKnots;
            tape.alphaMaxKnots = result.estimatedMaxKnots;
        }
    }
}
