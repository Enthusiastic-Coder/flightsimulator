#include "FlightEnvelopeSpeeds.h"
#include "A320HighLiftReference.h"

#include <algorithm>
#include <array>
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

namespace A320FlightEnvelope
{
namespace
{
using A320HighLiftReference::configurations;
using A320HighLiftReference::interpolate;

// A320-214 / CFM56-5B4. FAA TCDS A28NM, A320 Airspeed Limits.
// https://downloads.regulations.gov/FAA-2021-0799-0001/attachment_3.pdf
constexpr double vmo = 350, mmo = 0.82, vle = 280, mle = 0.67;
constexpr std::array<double, 6> vfe{vmo, 230, 215, 200, 185, 177};
constexpr std::array<double, 4> nextVfe{vfe[1], vfe[3], vfe[4], vfe[5]};
// ISA pressure at FL200. Airbus Safety First, Control Your Speed (Descent).
constexpr double nextVfeMinimumPressure = 46563.2;
constexpr std::array<double, 6> vlsFactor{1.28, 1.23, 1.23, 1.23, 1.23, 1.23};
constexpr double slatFactor = 1.22, flapTwoFactor = 1.42, flapThreeFactor = 1.34;

// Configurable SIM-only margins below the existing low-speed reference stall
// AoA, in CLEAN, 1, 1+F, 2, 3, FULL order. These are engineering estimates.
// Airbus publishes how the cues behave, not the FAC's AoA schedules.
constexpr std::array<double, 6> protMarginDeg{4, 4, 4, 4, 4, 4};
constexpr std::array<double, 6> maxMarginDeg{2, 2, 2, 2, 2, 2};
constexpr double alphaMinCas = 70, alphaFilterSeconds = 0.35;

double actualProgress(double flap, double slat)
{
    double progress = 0.0;
    for (std::size_t i = 1; i < configurations.size(); ++i)
    {
        const auto& a = configurations[i - 1];
        const auto& b = configurations[i];
        const bool flapMoves = b.flapDeg > a.flapDeg;
        const bool slatMoves = b.slatDeg > a.slatDeg;
        const auto fraction = [](double angle, double from, double to) {
            return std::clamp((angle - from) / (to - from), 0.0, 1.0);
        };
        const double flapPart = flapMoves ? fraction(flap, a.flapDeg, b.flapDeg) : 0.0;
        const double slatPart = slatMoves ? fraction(slat, a.slatDeg, b.slatDeg) : 0.0;
        progress += (flapPart + slatPart) / (int(flapMoves) + int(slatMoves));
    }
    return progress;
}
}

std::optional<Reading> calculate(const State& state, const Reading* previous, double dt)
{
    const auto cas = FlightEnvelope::calibratedKnots(state.mach, state.pressurePa);
    if (!cas || !std::isfinite(state.massKg) || state.massKg <= 0 ||
        !std::isfinite(state.densityKgM3) || state.densityKgM3 <= 0 ||
        !std::isfinite(state.soundSpeedMps) || state.soundSpeedMps <= 0 ||
        !std::isfinite(state.flapDeg) || !std::isfinite(state.slatDeg) ||
        state.configuration < 0 || state.configuration >= static_cast<int>(configurations.size()) ||
        state.lever < 0 || state.lever > 4)
        return std::nullopt;

    const double progress = actualProgress(state.flapDeg, state.slatDeg);
    const auto a = static_cast<std::size_t>(progress);
    const auto b = std::min(a + 1, configurations.size() - 1);
    const auto blend = [&](double low, double high) { return interpolate(low, high, progress - a); };
    const auto liftSpeed = [&](double cl, double factor) {
        const double tas = std::sqrt(2.0 * state.massKg * gravity /
            (state.densityKgM3 * A320HighLiftReference::referenceAreaM2 * cl));
        return FlightEnvelope::calibratedKnots(factor * tas / state.soundSpeedMps, state.pressurePa);
    };

    const double clMax = blend(configurations[a].clMax, configurations[b].clMax);
    const auto stall = liftSpeed(clMax, 1.0);
    const auto vls = liftSpeed(clMax, blend(vlsFactor[a], vlsFactor[b]));
    if (!stall || !vls)
        return std::nullopt;

    Reading result;
    auto& tape = result.tape;
    result.casKnots = *cas;
    result.mach = state.mach;
    result.stallKnots = *stall;
    result.vlsKnots = *vls;
    result.zeroLiftDeg = blend(configurations[a].zeroLiftDeg, configurations[b].zeroLiftDeg);
    const double stallDeg = blend(configurations[a].stallDeg, configurations[b].stallDeg);
    result.alphaProtDeg = stallDeg - blend(protMarginDeg[a], protMarginDeg[b]);
    result.alphaMaxDeg = stallDeg - blend(maxMarginDeg[a], maxMarginDeg[b]);
    if (std::isfinite(state.aoaDeg))
        result.aoaDeg = state.aoaDeg;

    // The A320 indication follows the lever, with the authoritative variant
    // of detent 1 distinguishing slats-only from 1+F.
    const int selected = state.lever == 0 ? 0 : state.lever == 1 ? (state.configuration == 2 ? 2 : 1)
                                                                 : state.lever + 1;
    auto vmax = std::min(vfe[selected], FlightEnvelope::calibratedKnots(mmo, state.pressurePa).value_or(vmo));
    if (state.gearOut)
        vmax = std::min({vmax, vle, FlightEnvelope::calibratedKnots(mle, state.pressurePa).value_or(vle)});
    tape.maximumKnots = vmax;
    if (state.airborne && state.lever < 4 && state.pressurePa > nextVfeMinimumPressure)
        tape.nextFlapKnots = nextVfe[state.lever];
    if (state.airborne)
    {
        tape.lowestKnots = *vls;
        switch (state.lever)
        {
        case 0:
        {
            if (progress > 0.0)
                break;
            constexpr auto clean = configurations.front();
            // Best-L/D proxy from the whole-aircraft reference drag polar.
            tape.manoeuvre = SpeedTapeEnvelope::Manoeuvre::GreenDot;
            tape.manoeuvreKnots = liftSpeed(std::sqrt(clean.cd0 / clean.inducedK), 1.0);
            break;
        }
        case 1:
            tape.manoeuvre = SpeedTapeEnvelope::Manoeuvre::Slat;
            tape.manoeuvreKnots = liftSpeed(configurations.front().clMax, slatFactor);
            break;
        case 2:
        case 3:
            tape.manoeuvre = SpeedTapeEnvelope::Manoeuvre::Flap;
            tape.manoeuvreKnots = liftSpeed(configurations[selected].clMax, state.lever == 2 ? flapTwoFactor : flapThreeFactor);
            break;
        default:
            break;
        }
    }

    tape.alphaAdvisory = state.alphaAdvisory;
    if (state.airborne && *cas >= alphaMinCas && result.aoaDeg && *result.aoaDeg > result.zeroLiftDeg &&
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
                *target = interpolate(*old, *target, -std::expm1(-std::max(dt, 0.0) / alphaFilterSeconds));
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
    return result;
}
}
