#include "A320EngineModel.h"
#include "EngineResponse.h"

#include <algorithm>
#include <cmath>

namespace
{
constexpr double seaLevelPressure = 101325;
constexpr double seaLevelTemperature = 288.15;
constexpr TurbofanDynamics::Profile cfm56{A320EngineModel::ratedThrustNewtons, 318.15, A320EngineModel::n1ReferenceRpm,
    {A320EngineModel::groundIdleN1, 30, 100, A320EngineModel::n1Limit, 1.35, 1.9},
    {A320EngineModel::groundIdleN2, 65, 98, A320EngineModel::n2Limit, 0.95, 1.55},
    {}, 0.025, 0.72, 2.3, 0.65, 0.35};
}

TurbofanDynamics::State TurbofanDynamics::idle(const Profile& profile)
{
    State state;
    state.commandedN1 = state.n1 = profile.fan.groundIdle;
    state.n2 = profile.core.groundIdle;
    state.n3 = profile.third.groundIdle;
    return state;
}

void A320EngineModel::advance(A320EngineState& state, double throttlePercent, bool flightIdle, double dt,
                             double pressure, double temperature, double trueAirspeed, double ratingNewtons)
{
    TurbofanDynamics::advance(state, cfm56, throttlePercent, flightIdle, dt, pressure, temperature,
                              trueAirspeed, ratingNewtons);
}

void TurbofanDynamics::advance(State& state, const Profile& profile, double throttlePercent, bool flightIdle,
                              double dt, double pressure, double temperature, double trueAirspeed, double ratingNewtons)
{
    if (!std::isfinite(throttlePercent) || !std::isfinite(dt) || dt < 0 ||
        !std::isfinite(pressure) || pressure <= 0 ||
        !std::isfinite(temperature) || temperature <= 0 || !std::isfinite(trueAirspeed) ||
        !std::isfinite(ratingNewtons) || ratingNewtons <= 0)
        return;

    state.throttlePercent = std::clamp(throttlePercent, 0.0, 100.0);
    const double mach = std::clamp(trueAirspeed / std::sqrt(1.4 * 287.05 * temperature), 0.0, 1.0);
    const double inletTemperatureRatio = temperature * (1 + 0.2 * mach * mach) / seaLevelTemperature;
    const auto rated = [inletTemperatureRatio](const Spool& rotor) {
        return std::clamp(rotor.design * std::sqrt(inletTemperatureRatio), 80.0, rotor.limit);
    };
    const double ratedN1 = rated(profile.fan);
    const double lever = state.throttlePercent * 0.01;
    const auto target = [flightIdle](const Spool& rotor, double limit, double fraction) {
        const double idleSpeed = flightIdle ? rotor.flightIdle : rotor.groundIdle;
        return idleSpeed + (limit - idleSpeed) * fraction;
    };
    state.commandedN1 = target(profile.fan, ratedN1, std::pow(lever, profile.leverExponent));
    state.n1 = advanceEngineResponse(state.n1, state.commandedN1, dt, profile.fan.upSeconds, profile.fan.downSeconds);
    const auto updateCore = [&](double current, const Spool& rotor) {
        return advanceEngineResponse(current, target(rotor, rated(rotor), std::sqrt(lever)), dt, rotor.upSeconds, rotor.downSeconds);
    };
    state.n2 = updateCore(state.n2, profile.core);
    if (profile.third.limit > 0)
        state.n3 = updateCore(state.n3, profile.third);

    const double hotDayLapse = std::sqrt(std::min(1.0, profile.flatRatingKelvin / temperature));
    state.availableThrustNewtons = ratingNewtons * std::pow(pressure / seaLevelPressure, profile.pressureExponent)
        * (1 - profile.machLapse * mach) * hotDayLapse;
    const double idleFan = std::pow(profile.fan.groundIdle, profile.fanExponent);
    const double fanWork = (std::pow(state.n1, profile.fanExponent) - idleFan) /
        (std::pow(ratedN1, profile.fanExponent) - idleFan);
    state.thrustNewtons = state.availableThrustNewtons *
        (profile.idleThrust + (1 - profile.idleThrust) * std::clamp(fanWork, 0.0, 1.0));
}
