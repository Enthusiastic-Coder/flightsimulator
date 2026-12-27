#pragma once

#include "SweptWingAerodynamics.h"
#include "A380HighLiftAerodynamics.h"
#include "A380GearAerodynamics.h"

namespace A380CleanAerodynamics
{
enum class Stage { Original, Tabulated, FiniteWing, BoundedMach, Final };

inline constexpr double referenceArea = 845.0;
inline constexpr double span = 79.8;
inline constexpr double aspectRatio = span * span / referenceArea;
inline constexpr double halfChordSweepDeg = 30.3; // Root-to-tip half-chord line in the .body file.
inline constexpr double efficiency = .75; // Existing wing strip inputs.
inline constexpr double sourceSlope = .113;
inline constexpr double sourcePeak = 1.65;
inline constexpr double zeroLiftAoADeg = -.280 / sourceSlope;
inline constexpr double peakLimit = sourcePeak / (1 + sourcePeak / (SweptWingAerodynamics::pi * aspectRatio * efficiency));
inline constexpr double maximumMach = .88;
// Aggregate omitted drag on the 845 m² reference. Smallest mean absolute
// error among the tested increments against OpenAP across five conditions.
inline constexpr double residualParasiteCd = 0.00665;

struct AirframeEffects
{
    bool cleanTailWake = true;
    double parasiteCd = residualParasiteCd;
    A380HighLiftAerodynamics::Calibration devices = A380HighLiftAerodynamics::Calibration::Stage2;
    double gearCd = -1.0; // Reproduce the generic fully-down model in historical diagnostics.
};
inline constexpr AirframeEffects stage1Effects{false,0.0};
inline constexpr AirframeEffects productionEffects{true,residualParasiteCd,A380HighLiftAerodynamics::Calibration::Wake,
                                                  A380GearAerodynamics::coefficient};
inline constexpr SweptWingAerodynamics::LiftModel liftModel{
    aspectRatio, halfChordSweepDeg, sourceSlope / SweptWingAerodynamics::radians,
    sourceSlope, sourcePeak, peakLimit, maximumMach};

inline double legacyLift(double cl, double liftingFactor, double mach)
{
    const double bounded = std::clamp(mach, 0.0, maximumMach);
    return cl / ((1.0 + std::abs(cl) / liftingFactor) * std::sqrt(1.0 - bounded * bounded));
}
}
