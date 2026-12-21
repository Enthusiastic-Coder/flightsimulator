#include "A320EngineModel.h"

#include <algorithm>
#include <cmath>

namespace
{
constexpr double seaLevelPressure = 101325;
constexpr double seaLevelTemperature = 288.15;
constexpr double flatRatingTemperature = 318.15; // 45 °C, CFM56-5B4.
// Idle schedules, lever curves, thrust lapse and time constants are simulator
// calibration parameters. The type certificate defines rating and limits.
constexpr double flightIdleN1 = 30;
constexpr double flightIdleN2 = 65;
constexpr double idleThrustFraction = 0.025;
constexpr double leverExponent = 0.72;
constexpr double fanExponent = 2.3;
constexpr double pressureLapseExponent = 0.65;
constexpr double machLapse = 0.35;
constexpr double n1UpSeconds = 1.35, n1DownSeconds = 1.9;
constexpr double n2UpSeconds = 0.95, n2DownSeconds = 1.55;

double spool(double current, double target, double dt, double up, double down)
{
    const double timeConstant = target > current ? up : down;
    return current + (target - current) * -std::expm1(-dt / timeConstant);
}
}

void A320EngineModel::advance(A320EngineState& state, double throttlePercent, bool flightIdle, double dt,
                             double pressure, double temperature, double trueAirspeed, double ratingNewtons)
{
    if (!std::isfinite(throttlePercent) || !std::isfinite(dt) || dt < 0 ||
        !std::isfinite(pressure) || pressure <= 0 ||
        !std::isfinite(temperature) || temperature <= 0 || !std::isfinite(trueAirspeed) ||
        !std::isfinite(ratingNewtons) || ratingNewtons <= 0)
        return;

    state.throttlePercent = std::clamp(throttlePercent, 0.0, 100.0);
    const double mach = std::clamp(trueAirspeed / std::sqrt(1.4 * 287.05 * temperature), 0.0, 1.0);
    const double inletTemperatureRatio = temperature * (1 + 0.2 * mach * mach) / seaLevelTemperature;
    const double ratedN1 = std::clamp(100 * std::sqrt(inletTemperatureRatio), 80.0, n1Limit);
    const double ratedN2 = std::clamp(98 * std::sqrt(inletTemperatureRatio), 80.0, n2Limit);
    const double idleN1 = flightIdle ? flightIdleN1 : groundIdleN1;
    const double idleN2 = flightIdle ? flightIdleN2 : groundIdleN2;
    const double lever = state.throttlePercent * 0.01;
    state.commandedN1 = idleN1 + (ratedN1 - idleN1) * std::pow(lever, leverExponent);
    const double targetN2 = idleN2 + (ratedN2 - idleN2) * std::sqrt(lever);
    state.n1 = spool(state.n1, state.commandedN1, dt, n1UpSeconds, n1DownSeconds);
    state.n2 = spool(state.n2, targetN2, dt, n2UpSeconds, n2DownSeconds);

    const double hotDayLapse = std::sqrt(std::min(1.0, flatRatingTemperature / temperature));
    state.availableThrustNewtons = ratingNewtons * std::pow(pressure / seaLevelPressure, pressureLapseExponent)
        * (1 - machLapse * mach) * hotDayLapse;
    const double idleFan = std::pow(groundIdleN1, fanExponent);
    const double fanWork = (std::pow(state.n1, fanExponent) - idleFan) / (std::pow(ratedN1, fanExponent) - idleFan);
    state.thrustNewtons = state.availableThrustNewtons *
        (idleThrustFraction + (1 - idleThrustFraction) * std::clamp(fanWork, 0.0, 1.0));
}
