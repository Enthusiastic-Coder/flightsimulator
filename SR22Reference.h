#pragma once
#include "AircraftHighLift.h"
#include <algorithm>
#include <array>
#include <cmath>

namespace SR22Reference {
inline constexpr double pi = 3.14159265358979323846;
inline constexpr double g = 9.80665;
inline constexpr double rho0 = 1.225;
inline constexpr double massMax = 3600 * 0.45359237;
inline constexpr double area = 144.9 * 0.09290304;
inline constexpr double span = 11.67;
inline constexpr double powerRated = 310 * 745.699872;
inline constexpr double propDiameter = 78 * .0254;
inline constexpr double rpmRated = 2700;
inline constexpr double idleRpm = 700;
inline constexpr double idlePowerFraction = 0.025;
inline constexpr double knot = .514444;
inline constexpr double ar = span*span/area;
inline constexpr double oswald = .745; // matches existing AeroSectionForceGenerator
struct Config { double flapDeg, stallKcas, zeroLift, stallAoA, cd0; };
inline constexpr std::array<Config,3> configs{{
    {0,71.5,-3.0,14.0,.026},
    {16,66.5,-5.5,14.5,.037},
    {32,60.5,-8.5,15.0,.064}
}};
struct Coefficients { double cl, cd; };
inline double mix(double a,double b,double f) { return a+(b-a)*f; }
inline double smooth(double x) { x=std::clamp(x,0.,1.); return x*x*(3-2*x); }
inline double clMax(const Config& c) {
    return 2*massMax*g/(rho0*area*std::pow(c.stallKcas*knot,2));
}
inline Coefficients evaluate(const Config& c,double alpha) {
    if(!std::isfinite(alpha)) return {0,0};
    alpha=std::remainder(alpha,360.);
    const double peak=clMax(c), shoulder=3., knee=c.stallAoA-shoulder;
    const double slope=peak/(c.stallAoA-c.zeroLift-shoulder/2);
    double cl=slope*(alpha-c.zeroLift);
    double separation=0;
    if(alpha>=c.stallAoA) {
        separation=smooth((alpha-c.stallAoA)/(45.-c.stallAoA));
        cl=mix(peak,1.1*std::sin(2*alpha*pi/180),separation);
    } else if(alpha>knee) {
        const double dx=alpha-knee;
        cl=slope*(knee-c.zeroLift)+slope*(dx-dx*dx/(2*shoulder));
    } else if(cl<-.8) {
        cl=-.8-.35*std::tanh((-cl-.8)/.35);
        separation=smooth((-alpha-20)/25);
        cl=mix(cl,1.1*std::sin(2*alpha*pi/180),separation);
    }
    const double cd=c.cd0+cl*cl/(pi*ar*.80);
    return {cl,mix(cd,.035+1.6*std::pow(std::sin(alpha*pi/180),2),separation)};
}
// Actual flap position in degrees, not the selected detent.
inline Coefficients evaluate(double flapDeg,double alpha) {
    if(!std::isfinite(flapDeg)||!std::isfinite(alpha)) return {0,0};
    const double p=std::clamp(flapDeg,0.,32.)/16.;
    const auto i=static_cast<unsigned>(p),j=std::min(i+1,2u);
    const auto a=evaluate(configs[i],alpha),b=evaluate(configs[j],alpha);
    return {mix(a.cl,b.cl,p-i),mix(a.cd,b.cd,p-i)};
}
inline double updateFlap(double actual,int detent,double dt) {
    if(!std::isfinite(actual)||!std::isfinite(dt)||dt<0) return std::clamp(std::isfinite(actual)?actual:0.,0.,32.);
    actual=std::clamp(actual,0.,32.);
    double target=16.*std::clamp(detent,0,2);
    constexpr double degreesPerSecond=4.; // assumed 8 seconds full travel
    return advanceHighLiftSurface(actual,target,degreesPerSecond*dt);
}
// Power-limited actuator disk approximation; not a blade-element/engine map.
// rho in kg/m^3, air-relative speed along the propeller axis in m/s,
// and shaft power fraction before the normally aspirated density lapse.
inline double thrust(double shaftPowerFraction,double rho,double axialSpeed) {
    if(!std::isfinite(shaftPowerFraction)||!std::isfinite(rho)||!std::isfinite(axialSpeed)||rho<=0||shaftPowerFraction<=0) return 0;
    const double V=std::max(0.,axialSpeed);
    const double A=pi*propDiameter*propDiameter/4;
    const double shaft=powerRated*std::clamp(rho/rho0,0.,1.)*std::clamp(shaftPowerFraction,0.,1.);
    const double P=.78*shaft;
    double lo=0,hi=std::cbrt(P/(2*rho*A));
    for(int k=0;k<48;++k) {
        const double vi=(lo+hi)/2;
        if(2*rho*A*vi*(V+vi)*(V+vi)>P) hi=vi; else lo=vi;
    }
    const double vi=(lo+hi)/2;
    return 2*rho*A*vi*(V+vi);
}
// Approximate propeller phase for the exterior, not an engine governor model.
inline double advancePropeller(double angle,double rpm,double dt) {
    if(!std::isfinite(angle)||!std::isfinite(rpm)||!std::isfinite(dt)||dt<0) return 0;
    const double v=std::fmod(angle+6*std::clamp(rpm,0.,rpmRated)*dt,360.);
    return v<0?v+360:v;
}
} // namespace SR22Reference
