#pragma once

namespace TurbofanDynamics
{
struct Spool
{
    double groundIdle, flightIdle, design, limit, upSeconds, downSeconds;
};

struct Profile
{
    double ratingNewtons, flatRatingKelvin, fanRpm;
    Spool fan, core, third;
    double idleThrust, leverExponent, fanExponent, pressureExponent, machLapse;
};

// EASA E.012 Trent 970-84, and a nominal Pegasus F402-RR-408 static rating.
// Off-design, idle and transient parameters are simulator estimates.
inline constexpr Profile trent970{334290, 303.15, 2900,
    {20, 29, 96, 97.2, 1.65, 2.15}, {55, 64, 97, 98.7, 1.10, 1.65},
    {61, 69, 97, 97.8, 0.90, 1.40}, 0.022, 0.78, 2.45, 0.68, 0.39};
inline constexpr Profile pegasus408{105000, 303.15, 0,
    {30, 35, 100, 105, 1.45, 1.65}, {55, 60, 100, 105, 1.05, 1.45},
    {}, 0.035, 0.83, 2.1, 0.83, 0.25};

struct State
{
    double throttlePercent = 0, commandedN1 = 22, n1 = 22, n2 = 60;
    double thrustNewtons = 0, availableThrustNewtons = 0;
    int recorded = 0;
    double n3 = 0;
};

State idle(const Profile& profile);
void advance(State& state, const Profile& profile, double throttlePercent, bool flightIdle, double dt,
             double pressure, double temperature, double trueAirspeed, double ratingNewtons);
}
