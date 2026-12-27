#pragma once

#include <optional>

struct SpeedTapeEnvelope
{
    enum class Manoeuvre { None, GreenDot, Slat, Flap };
    Manoeuvre manoeuvre = Manoeuvre::None;
    std::optional<double> manoeuvreKnots, nextFlapKnots, maximumKnots, lowestKnots;
    std::optional<double> alphaProtKnots, alphaMaxKnots;
    bool alphaAdvisory = false;

    bool operator==(const SpeedTapeEnvelope& other) const
    {
        return manoeuvre == other.manoeuvre && manoeuvreKnots == other.manoeuvreKnots &&
            nextFlapKnots == other.nextFlapKnots && maximumKnots == other.maximumKnots &&
            lowestKnots == other.lowestKnots && alphaProtKnots == other.alphaProtKnots &&
            alphaMaxKnots == other.alphaMaxKnots && alphaAdvisory == other.alphaAdvisory;
    }
};

namespace FlightEnvelope
{
// Ideal subsonic pitot calibration without instrument or position error.
std::optional<double> calibratedKnots(double mach, double staticPressurePa);
}

namespace A320FlightEnvelope
{
struct State
{
    double massKg, mach, pressurePa, densityKgM3, soundSpeedMps, aoaDeg;
    int lever, configuration;
    double flapDeg, slatDeg;
    bool gearOut, airborne, alphaAdvisory;
};

struct Reading
{
    SpeedTapeEnvelope tape;
    double casKnots = 0, mach = 0, stallKnots = 0, vlsKnots = 0;
    double zeroLiftDeg = 0, alphaProtDeg = 0, alphaMaxDeg = 0;
    std::optional<double> aoaDeg;
    // Computed whether or not the optional bands are shown.
    std::optional<double> estimatedProtKnots, estimatedMaxKnots;
};

// Previous alpha speeds are used for live display smoothing only. Pass nullptr
// for sampled replay/export frames, whose readings must be independent of history.
std::optional<Reading> calculate(const State& state, const Reading* previous = nullptr, double dt = 0.0);
}
