#pragma once
#include <algorithm>
#include <cmath>

namespace GibraltarOcean {
constexpr double period = 120.;
constexpr double metresPerLongitudeDegree = 90000.;
constexpr double metresPerLatitudeDegree = 111000.;
struct XY { double x, y; };
// Fixed regional equirectangular frame: east and north, not camera-relative.
inline XY metres(double latitude, double longitude) {
    return {(longitude+6.)*metresPerLongitudeDegree,(latitude-36.)*metresPerLatitudeDegree};
}
inline XY windTo(double windFromDegrees) {
    const auto a = windFromDegrees * 3.14159265358979323846 / 180.;
    return {-std::sin(a),-std::cos(a)};
}
inline double advanceClock(double seconds,double dt) {
    if (!std::isfinite(seconds)) seconds=0.;
    if (!std::isfinite(dt) || dt<0.) dt=0.;
    return std::fmod(seconds+std::min(dt,.25),period);
}
inline double strength(double knots) {
    return std::clamp((std::isfinite(knots)?knots:0.)/25.,0.,1.);
}
inline double wakeStrength(double speed) {
    return std::clamp((std::isfinite(speed)?speed-0.5:0.)/5.,0.,1.);
}
}
