#pragma once

#include "TurbofanDynamics.h"

namespace A320EngineModel
{
// EASA E.003, CFM56-5B4. Spool indications use reference RPM, with separate limits.
inline constexpr double ratedThrustNewtons = 120100;
inline constexpr double n1ReferenceRpm = 5000;
inline constexpr double n1Limit = 104;
inline constexpr double n2Limit = 105;
inline constexpr double groundIdleN1 = 22;
inline constexpr double groundIdleN2 = 60;
}

using A320EngineState = TurbofanDynamics::State;

namespace A320EngineModel
{
// Ambient inputs are Pa, K and true airspeed in m/s. This is a descriptive
// installed-force approximation with a static rating anchor.
void advance(A320EngineState& state, double throttlePercent, bool flightIdle, double dt,
             double pressure, double temperature, double trueAirspeed, double ratingNewtons);
}
