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

enum class Aircraft { A320, A380 };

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
    int lever = 0, configuration = 0;
    double flapDeg = 0, slatDeg = 0;
    double casKnots = 0, mach = 0, stallKnots = 0, vlsKnots = 0;
    double zeroLiftDeg = 0, alphaProtDeg = 0, alphaMaxDeg = 0;
    std::optional<double> sampledPeakAlphaDeg;
    std::optional<double> aoaDeg, currentFlapLimitKnots, vmaxKnots;
    // Computed whether or not the optional bands are shown.
    std::optional<double> estimatedProtKnots, estimatedMaxKnots;
};

bool valid(const State& state);
std::optional<double> liftSpeed(const State& state, double areaM2, double liftCoefficient, double tasFactor = 1.0);
double maximumSpeed(const State& state, double vmo, double mmo, double vle, double mle, double flapLimit);
void setAlphaEnvelope(Aircraft aircraft, const State& state, Reading& reading,
                      double minimumCas, const Reading* previous, double dt);
}

// Previous alpha speeds are used for live display smoothing only. Pass nullptr
// for sampled replay/export frames, whose readings must be independent of history.
namespace A320FlightEnvelope
{
std::optional<FlightEnvelope::Reading> calculate(const FlightEnvelope::State& state,
                                                 const FlightEnvelope::Reading* previous = nullptr, double dt = 0.0);
}

namespace A380FlightEnvelope
{
std::optional<FlightEnvelope::Reading> calculate(const FlightEnvelope::State& state,
                                                 const FlightEnvelope::Reading* previous = nullptr, double dt = 0.0);
}
