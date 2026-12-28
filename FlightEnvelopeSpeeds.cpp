#include "FlightEnvelopeSpeeds.h"
#include "AirbusAlphaCalibrationData.h"

#include <algorithm>
#include <cmath>

namespace
{
constexpr double knot = 1852.0 / 3600.0;
constexpr double seaLevelSoundSpeed = 340.293988;
constexpr double seaLevelPressure = 101325.0;
constexpr double gravity = 9.80665;
using FlightEnvelope::AlphaCalibration::Boundary;

struct Bracket { std::size_t low, high; double fraction; };

Bracket bracket(const double* axis, std::size_t count, double value)
{
    const auto high = static_cast<std::size_t>(std::upper_bound(axis, axis + count, value) - axis);
    if (high == 0 || high == count)
    {
        const auto end = high == 0 ? 0 : count - 1;
        return {end, end, 0.};
    }
    const auto low = high - 1;
    return {low, high, (value - axis[low]) / (axis[high] - axis[low])};
}

Boundary blend(const Boundary& a, const Boundary& b, double t)
{
    return {a.zeroLift + t * (b.zeroLift - a.zeroLift),
            a.protection + t * (b.protection - a.protection),
            a.maximum + t * (b.maximum - a.maximum),
            a.peak + t * (b.peak - a.peak)};
}

template<std::size_t Mach, std::size_t LowMach, std::size_t Flap, std::size_t Slat>
std::optional<Boundary> sampledBoundary(const FlightEnvelope::State& state,
    const double (&mach)[Mach], const double (&flap)[Flap], const double (&slat)[Slat],
    const Boundary (&clean)[Mach], const Boundary (&highLift)[LowMach][Flap][Slat])
{
    constexpr double tolerance = 1e-5; // Allow float surface and Mach roundoff at the boundary.
    if (state.mach < mach[0] - tolerance || state.mach > mach[Mach-1] + tolerance ||
        state.flapDeg < -tolerance || state.flapDeg > flap[Flap-1] + tolerance ||
        state.slatDeg < -tolerance || state.slatDeg > slat[Slat-1] + tolerance)
        return {};
    if (state.flapDeg <= tolerance && state.slatDeg <= tolerance)
    {
        const auto m = bracket(mach, Mach, state.mach);
        return blend(clean[m.low], clean[m.high], m.fraction);
    }
    if (state.mach > mach[LowMach-1] + tolerance)
        return {};
    const auto m = bracket(mach, LowMach, state.mach);
    const auto f = bracket(flap, Flap, state.flapDeg);
    const auto s = bracket(slat, Slat, state.slatDeg);
    const auto angleBlend = [&](std::size_t index) {
        const auto& slice = highLift[index];
        return blend(blend(slice[f.low][s.low], slice[f.low][s.high], s.fraction),
                     blend(slice[f.high][s.low], slice[f.high][s.high], s.fraction), f.fraction);
    };
    return blend(angleBlend(m.low), angleBlend(m.high), m.fraction);
}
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

void FlightEnvelope::setAlphaEnvelope(Aircraft aircraft, const State& state, Reading& result,
                                      double minimumCas, const Reading* previous, double dt)
{
    using namespace AlphaCalibration;
    auto& tape = result.tape;
    tape.alphaAdvisory = state.alphaAdvisory;
    const auto boundary = aircraft == Aircraft::A320
        ? sampledBoundary(state, a320Mach, a320Flap, a320Slat, a320Clean, a320HighLift)
        : sampledBoundary(state, a380Mach, a380Flap, a380Slat, a380Clean, a380HighLift);
    if (!boundary)
        return;
    result.sampledPeakAlphaDeg = boundary->peak;
    result.zeroLiftDeg = boundary->zeroLift;
    result.alphaProtDeg = boundary->protection;
    result.alphaMaxDeg = boundary->maximum;
    const double stallDeg = boundary->peak;
    constexpr double filterSeconds = 0.35;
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
