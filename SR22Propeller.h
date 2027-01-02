#pragma once

#include "SR22Reference.h"
#include <utility>

namespace SR22Propeller
{
inline constexpr double rpmPerRadSecond=60/(2*SR22Reference::pi);
inline constexpr double rotorInertia=3.8; // kg m², provisional propeller/spinner and crank equivalent.
inline constexpr double pitchLow=15, pitchHigh=42, pitchRate=12;
inline constexpr unsigned blades=3, strips=8;
inline constexpr double radius=SR22Reference::propDiameter/2;
inline constexpr double diskArea=SR22Reference::pi*radius*radius;
inline constexpr double ratedOmega=SR22Reference::rpmRated/rpmPerRadSecond;

enum class EngineMode { Running, Windmill, Locked };

struct State { double omega=SR22Reference::idleRpm/rpmPerRadSecond, pitch=pitchLow, power=SR22Reference::idlePowerFraction; };
struct Loads
{
    double thrust=0, propTorque=0, diskInflow=0, engineTorque=0, lossTorque=0, housingTorque=0;
    double shaftPower=0, availablePower=0, propPower=0, usefulPower=0;
    double advanceRatio=0, ct=0, cq=0, cp=0, efficiency=0;
};

// Geometry represents one conventional tapered and twisted 78-inch blade.
// Pitch is the blade angle at the 75% station. The coefficients are an
// engineering estimate and are shared by powered and autorotating states.
struct Strip { double radius, area, twist; };
inline constexpr auto geometry=[] {
    std::array<Strip,strips> result{};
    for (unsigned i=0;i<strips;++i)
    {
        const double fraction=.24+.76*(i+.5)/strips;
        const double chord=.165-.079*fraction*fraction;
        result[i]={radius*fraction,blades*chord*radius*.76/strips,18*(.75-fraction)};
    }
    return result;
}();

inline std::pair<double,double> bladeLoads(double omega,double axial,double density,double pitch)
{
    constexpr double rad=SR22Reference::pi/180;
    double thrust=0,torque=0;
    for (const auto& strip : geometry)
    {
        const double tangential=omega*strip.radius;
        const double speed=std::hypot(tangential,axial);
        if (speed<1e-6)
            continue;
        const double sinFlow=axial/speed,cosFlow=tangential/speed;
        const double alpha=(pitch+strip.twist)*rad-std::atan2(axial,tangential);
        const double separated=SR22Reference::smooth((std::abs(alpha)-.23)/.67);
        const double lift=SR22Reference::mix(1.26*std::tanh(5.8*alpha/1.26),1.08*std::sin(2*alpha),separated);
        const double drag=.010+.015*lift*lift+1.35*separated*std::pow(std::sin(alpha),2);
        const double qArea=.5*density*speed*speed*strip.area;
        thrust+=qArea*(lift*cosFlow-drag*sinFlow);
        torque+=qArea*(lift*sinFlow+drag*cosFlow)*strip.radius;
    }
    return {thrust,torque};
}

inline Loads evaluate(State state,double axial,double density,EngineMode mode)
{
    Loads load;
    if (!std::isfinite(axial) || !std::isfinite(density) || density<=0)
        return load;
    if (mode==EngineMode::Locked)
        state.omega=0;
    // Bounded axial momentum closure. Restrict the turbine branch to small
    // induction where this axial streamtube approximation is applicable.
    double induced=0;
    const double lower=axial>0 ? -.22*axial : 0.;
    const double forward=std::max(0.,axial);
    for (int i=0;i<7;++i)
    {
        const auto [thrust,torque]=bladeLoads(state.omega,axial+induced,density,state.pitch);
        const double radicand=forward*forward+2*thrust/(density*diskArea);
        const double estimate=radicand>0 ? (std::sqrt(radicand)-forward)*.5 : lower;
        induced=.55*induced+.45*std::clamp(estimate,lower,36.);
    }
    const auto [thrust,torque]=bladeLoads(state.omega,axial+induced,density,state.pitch);
    load.thrust=thrust;
    load.propTorque=torque;
    load.diskInflow=induced;
    load.availablePower=SR22Reference::powerRated*std::clamp(density/SR22Reference::rho0,0.,1.);
    // The power rating is net of normal engine friction. Only incremental
    // pumping losses in the windmill condition are charged separately.
    if (mode==EngineMode::Running)
        load.engineTorque=load.availablePower*state.power/std::max(state.omega,.62*ratedOmega);
    else if (mode==EngineMode::Windmill)
        load.lossTorque=16*std::tanh(state.omega/8)+.22*state.omega;
    load.housingTorque=mode==EngineMode::Locked ? torque : load.engineTorque-load.lossTorque;
    load.shaftPower=load.engineTorque*state.omega;
    load.propPower=torque*state.omega;
    load.usefulPower=thrust*axial;
    const double n=state.omega/(2*SR22Reference::pi);
    if (n>1)
    {
        const double d=SR22Reference::propDiameter;
        const double scale=density*n*n*d*d*d*d;
        load.advanceRatio=axial/(n*d);
        load.ct=thrust/scale;
        load.cq=torque/(scale*d);
        load.cp=2*SR22Reference::pi*load.cq;
    }
    if (load.shaftPower>1 && load.usefulPower>0)
        load.efficiency=load.usefulPower/load.shaftPower;
    return load;
}

inline double powerCommand(double lever)
{
    return SR22Reference::idlePowerFraction+(1-SR22Reference::idlePowerFraction)*std::pow(std::clamp(lever,0.,1.),1.18);
}

inline double governorOmega(double lever)
{
    return (2450+250*SR22Reference::smooth((lever-.58)/.42))/rpmPerRadSecond;
}

inline double netTorque(const Loads& load) { return load.engineTorque-load.lossTorque-load.propTorque; }

inline Loads advance(State& state,double throttle,double axial,double density,EngineMode mode,double dt)
{
    const double target=mode==EngineMode::Running ? powerCommand(throttle) : 0.;
    const int steps=std::clamp(static_cast<int>(std::ceil(std::clamp(dt,0.,.25)*120)),1,30);
    const double step=std::clamp(dt,0.,.25)/steps;
    auto load=evaluate(state,axial,density,mode);
    for (int i=0;i<steps && step>0;++i)
    {
        state.power+=(target-state.power)*(-std::expm1(-step/.32));
        // A windmilling crankshaft can still drive the governor oil pump.
        // With insufficient shaft speed, return toward the low-pitch stop.
        if (mode==EngineMode::Running || (mode==EngineMode::Windmill && state.omega>500/rpmPerRadSecond))
        {
            const double rate=std::clamp(1.6*(state.omega-governorOmega(throttle)),-pitchRate,pitchRate);
            state.pitch=std::clamp(state.pitch+step*rate,pitchLow,pitchHigh);
        }
        else if (mode==EngineMode::Windmill)
            state.pitch=std::max(pitchLow,state.pitch-step*pitchRate);
        state.omega=mode==EngineMode::Locked ? 0 :
            std::clamp(state.omega+step*netTorque(load)/rotorInertia,0.,3600/rpmPerRadSecond);
        load=evaluate(state,axial,density,mode);
    }
    return load;
}

// The fixed-state solver starts at a reproducible shaft equilibrium instead
// of advancing many seconds of physical time for each residual evaluation.
inline Loads settle(State& state,double throttle,double axial,double density,EngineMode mode, bool precise=false)
{
    state={governorOmega(throttle),pitchLow,mode==EngineMode::Running ? powerCommand(throttle) : 0.};
    if (mode==EngineMode::Locked)
    {
        state.omega=0;
        return evaluate(state,axial,density,mode);
    }
    auto bisect=[&](double& coordinate,double low,double high) {
        for (int i=0;i<(precise?36:18);++i)
        {
            coordinate=(low+high)*.5;
            if (netTorque(evaluate(state,axial,density,mode))>0)
                low=coordinate;
            else
                high=coordinate;
        }
    };
    if (netTorque(evaluate(state,axial,density,mode))>0)
    {
        state.pitch=pitchHigh;
        if (netTorque(evaluate(state,axial,density,mode))<0)
            bisect(state.pitch,pitchLow,pitchHigh);
        else
            bisect(state.omega,state.omega,3600/rpmPerRadSecond);
    }
    else
        bisect(state.omega,0,state.omega);
    return evaluate(state,axial,density,mode);
}
}
