#pragma once
#include <algorithm>
#include <array>
#include <cmath>

// Standalone low-speed whole-aircraft calibration targets for a hobby simulator.
// Not a certified flight model. Do not pass these directly as section .afl data.
namespace A320HighLiftReference {
inline constexpr double referenceAreaM2 = 122.4;
struct Configuration {
    const char* name;
    int lever;
    double slatDeg, flapDeg, clMax, zeroLiftDeg, stallDeg, cd0, inducedK;
};
inline constexpr std::array<Configuration, 6> configurations{{
    {"0",    0,  0,  0, 1.50,  -2.0, 14.0, .0240, .0375},
    {"1",    1, 18,  0, 2.19,  -2.5, 21.5, .0242, .0469},
    {"1+F",  1, 18, 10, 2.43,  -5.5, 20.0, .0393, .0396},
    {"2",    2, 22, 15, 2.76,  -8.5, 20.0, .0456, .0381},
    {"3",    3, 22, 20, 2.90, -10.5, 19.5, .0590, .0377},
    {"FULL", 4, 27, 35, 3.09, -13.5, 18.5, .0838, .0371}
}};
struct Coefficients { double cl, cd; };

inline double interpolate(double a, double b, double t) {
    return a + (b-a)*t;
}
inline double smooth(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t*t*(3.0-2.0*t);
}
// Linear attached lift with a C1 transition into the positive stall peak.
// Negative and post-stall branches are provisional illustrative approximations.
inline Coefficients evaluate(const Configuration& c, double alphaDeg) {
    constexpr double shoulder = 3.0;
    constexpr double rad = 0.017453292519943295;
    const double a = std::clamp(alphaDeg, -90.0, 90.0);
    const double slope = c.clMax / (c.stallDeg - c.zeroLiftDeg - shoulder/2);
    const double knee = c.stallDeg - shoulder;
    double cl = slope * (a-c.zeroLiftDeg);
    if (a >= c.stallDeg) {
        // Smoothly merge into illustrative flat-plate behaviour.
        const double t = smooth((a-c.stallDeg)/(45.0-c.stallDeg));
        cl = interpolate(c.clMax, 1.1*std::sin(2*a*rad), t);
    } else if (a > knee) {
        const double d = a-knee;
        cl = slope*(knee-c.zeroLiftDeg) + slope*(d-d*d/(2*shoulder));
    } else if (cl < -0.8) {
        // Smooth negative lift saturation, fading to the flat-plate branch.
        cl = -0.8 - 0.35*std::tanh((-cl-0.8)/0.35);
        cl = interpolate(cl, 1.1*std::sin(2*a*rad), smooth((-a-25.0)/20.0));
    }
    const double cd = c.cd0 + c.inducedK*cl*cl;
    // Parabolic drag is an attached-flow target only. Add a bounded separated-flow
    // component in this illustrative reference; never double-count it in the solver.
    const double separated = smooth((a-c.stallDeg)/(45.0-c.stallDeg));
    const double negSeparated = smooth((-a-20.0)/25.0);
    return {cl, interpolate(cd, 0.08+1.6*std::pow(std::sin(a*rad),2),
                             std::max(separated,negSeparated))};
}
// progress is a continuous aerodynamic configuration index, NOT the flap lever.
// 0 clean, 1 slats only, 2 CONF 1+F, 3 CONF 2, 4 CONF 3, 5 FULL.
// Use actual actuator position to determine progress; never jump on keypress.
inline Coefficients evaluate(double progress, double alphaDeg) {
    if (!std::isfinite(progress) || !std::isfinite(alphaDeg)) return {0,0};
    const double p=std::clamp(progress,0.0,5.0);
    const auto i=static_cast<std::size_t>(p);
    const auto j=std::min<std::size_t>(i+1,5);
    const auto a=evaluate(configurations[i],alphaDeg);
    const auto b=evaluate(configurations[j],alphaDeg);
    return {interpolate(a.cl,b.cl,p-i),interpolate(a.cd,b.cd,p-i)};
}
} // namespace A320HighLiftReference
