#pragma once

#include "SweptWingAerodynamics.h"

namespace A320CleanAerodynamics
{
using namespace SweptWingAerodynamics;
inline constexpr bool enabled = true;
inline constexpr double wingSpanMetres = 34.32;
inline constexpr double wingHalfChordSweepDeg = 19.73;
inline constexpr double tailHalfChordSweepDeg = 25.51;
inline constexpr double finHalfChordSweepDeg = 29.35;
inline constexpr double maxAttachedMach = 0.78;
inline constexpr double aircraftZeroLiftDrag = 0.018; // OpenAP A320 clean polar.
}
