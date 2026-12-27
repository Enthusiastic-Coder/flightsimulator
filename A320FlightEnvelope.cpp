#include "FlightEnvelopeSpeeds.h"
#include "A320HighLiftReference.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace A320FlightEnvelope
{
using FlightEnvelope::Reading;
using FlightEnvelope::State;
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
    if (!cas || !FlightEnvelope::valid(state) ||
        state.configuration >= static_cast<int>(configurations.size()))
        return std::nullopt;

    const double progress = actualProgress(state.flapDeg, state.slatDeg);
    const auto a = static_cast<std::size_t>(progress);
    const auto b = std::min(a + 1, configurations.size() - 1);
    const auto blend = [&](double low, double high) { return interpolate(low, high, progress - a); };
    const auto liftSpeed = [&](double cl, double factor) {
        return FlightEnvelope::liftSpeed(state, A320HighLiftReference::referenceAreaM2, cl, factor);
    };

    const double clMax = blend(configurations[a].clMax, configurations[b].clMax);
    const auto stall = liftSpeed(clMax, 1.0);
    const auto vls = liftSpeed(clMax, blend(vlsFactor[a], vlsFactor[b]));
    if (!stall || !vls)
        return std::nullopt;

    Reading result;
    auto& tape = result.tape;
    result.lever = state.lever;
    result.configuration = state.configuration;
    result.flapDeg = state.flapDeg;
    result.slatDeg = state.slatDeg;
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
    if (selected != 0)
        result.currentFlapLimitKnots = vfe[selected];
    result.vmaxKnots = FlightEnvelope::maximumSpeed(state, vmo, mmo, vle, mle, vfe[selected]);
    tape.maximumKnots = result.vmaxKnots;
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

    FlightEnvelope::setAlphaSpeeds(state, result, stallDeg, alphaMinCas, alphaFilterSeconds, previous, dt);
    return result;
}
}
