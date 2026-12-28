#pragma once

#include "MassProperties.h"

#include <vector>

namespace MassProperties
{
enum class Aircraft { A320, A380, SR22 };
enum class Distribution { Forward, Nominal, Aft, Asymmetric, WingFuel };

struct Profile
{
    const char* name;
    double authoredMass, estimatedEmpty, minimumTestMass, maximumTestMass;
    double takeoffReference, landingReference, zeroFuelReference;
    double wingFuel, centreFuel, trimFuel;
    double length, span;
    double forwardZ, aftZ; // Provisional simulator screen, body coordinates.
};

inline const Profile& profile(Aircraft aircraft)
{
    static const Profile a320{"A320",42800,42800,42800,62500,77000,64500,61000,12500,6229,0,
        37.57,34.1,-2.4,.4};
    static const Profile a380{"A380",276800,276800,276800,500000,575000,395000,373000,235000,12000,6983,
        72.73,79.75,-5.9,.1};
    static const Profile sr22{"SR22",1400,1060,1250,3600*.45359237,3600*.45359237,3600*.45359237,
        3400*.45359237,92*6*.45359237,0,0,7.92,11.67,-1.85,-.75};
    switch (aircraft)
    {
    case Aircraft::A320: return a320;
    case Aircraft::A380: return a380;
    case Aircraft::SR22: return sr22;
    }
    return sr22;
}

inline std::array<double,6> testMasses(Aircraft aircraft)
{
    switch (aircraft)
    {
    case Aircraft::A320: return {42800,50000,55000,62250,62500,77000};
    case Aircraft::A380: return {276800,300000,350000,400000,500000,575000};
    case Aircraft::SR22: return {1250,1350,1400,1500,1600,3600*.45359237};
    }
    return {};
}

inline const char* name(Distribution d)
{
    switch (d)
    {
    case Distribution::Forward: return "Forward";
    case Distribution::Nominal: return "Nominal";
    case Distribution::Aft: return "Aft";
    case Distribution::Asymmetric: return "Asymmetric payload";
    case Distribution::WingFuel: return "Wing-fuel priority";
    }
    return "Unknown";
}

struct Loading
{
    std::vector<Component> components;
    std::optional<State> state;
    double fuel=0, payload=0;
    const char* status="Valid diagnostic estimate";
};

inline Component box(const char* name,double mass,Vector3D p,Vector3D size,bool variable=false)
{
    return {name,mass,p,diagonal({mass*(size.y*size.y+size.z*size.z)/12,
        mass*(size.x*size.x+size.z*size.z)/12,mass*(size.x*size.x+size.y*size.y)/12}),{1,0,0,0},variable};
}

inline Loading loading(Aircraft aircraft,double mass,Distribution distribution)
{
    const auto& spec=profile(aircraft);
    Loading load;
    if (!std::isfinite(mass) || mass<spec.estimatedEmpty || mass>spec.takeoffReference)
    {
        load.status="Mass outside provisional component limits";
        return load;
    }
    auto add=[&](const char* label,double kg,Vector3D p,Vector3D size,bool variable=false) {
        if (kg>0) load.components.push_back(box(label,kg,p,size,variable));
    };
    const bool wide=aircraft==Aircraft::A380;
    const bool piston=aircraft==Aircraft::SR22;
    const double lateral=distribution==Distribution::Asymmetric ? (piston ? .31 : wide ? .7 : .42) : 0;
    const double bias=distribution==Distribution::Forward ? -1 : distribution==Distribution::Aft ? 1 : 0;
    const double extra=mass-spec.estimatedEmpty;
    if (piston)
    {
        add("Firewall forward including propeller",238,{0,1.18,-2.63},{.76,.7,1.14});
        add("Fuselage and empty cabin",465,{0,1.05,-1.12},{1.4,1.32,4.3});
        add("Left empty wing",126,{-2.15,.9,-.94},{4.1,.25,1.18});
        add("Right empty wing",126,{2.15,.9,-.94},{4.1,.25,1.18});
        add("Tail structure",63,{0,1.5,2.73},{2.6,1.15,1.3});
        add("Fixed gear",42,{0,.3,-1.33},{2.62,.29,1.4});
        load.fuel=std::min(spec.wingFuel,extra*(distribution==Distribution::WingFuel ? .61 : .48));
        load.payload=extra-load.fuel;
        // Convert station differences from published 154.9-inch fuel arm.
        // The native fuel datum is estimated from the authored wing.
        const auto station=[](double inches) { return -1.12+(inches-154.9)*.0254; };
        const double baggage=std::min(load.payload*(.07+.04*bias),130*.45359237);
        const double cabin=load.payload-baggage;
        const double front=std::clamp(.65-.17*bias,0.,1.)*cabin;
        const double rear=cabin-front;
        if (front>220 || rear>270 || mass-load.fuel>spec.zeroFuelReference)
        {
            load.status="Occupant or zero-fuel bound exceeded";
            return load;
        }
        add("Front occupants",front,{lateral,1.22,station(143.5)},{.96,.64,.48},true);
        add("Rear occupants",rear,{lateral,1.22,station(180)},{.96,.64,.48},true);
        add("Baggage",baggage,{lateral*.4,1.0,station(208)},{.72,.45,.65},true);
        add("Left usable fuel",load.fuel*.5,{-1.62,.9,station(154.9)},{2.05,.18,.8},true);
        add("Right usable fuel",load.fuel*.5,{1.62,.9,station(154.9)},{2.05,.18,.8},true);
    }
    else
    {
        const double engine=wide ? 6250 : 2400;
        const double wings=wide ? 66000 : 9400;
        const double gear=wide ? 19500 : 3000;
        const double tail=wide ? 16500 : 2700;
        add("Fuselage, systems and empty cabin",spec.estimatedEmpty-(wide ? 4 : 2)*engine-wings-gear-tail,
            {0,wide ? 6.8 : 4.15,wide ? -3.0 : -1.8},{wide ? 6.8 : 3.75,wide ? 7.1 : 3.75,spec.length*.88});
        const double wx=wide ? 16.6 : 7.1;
        add("Left empty wing",wings*.5,{-wx,wide ? 5.5 : 3.25,wide ? -1.9 : .12},{wide ? 27. : 13.,wide ? 2.4 : .8,wide ? 15. : 5.0});
        add("Right empty wing",wings*.5,{wx,wide ? 5.5 : 3.25,wide ? -1.9 : .12},{wide ? 27. : 13.,wide ? 2.4 : .8,wide ? 15. : 5.0});
        add("Tail structure",tail,{0,wide ? 9.1 : 5.7,wide ? 26. : 14.2},{wide ? 21. : 10.,wide ? 10. : 4.8,wide ? 9. : 4.2});
        add("Nose gear mass",gear*.16,{0,wide ? 1.7 : 1.3,wide ? -31.06 : -12.33},{1.0,2.0,1.2});
        for (const double side : {-1.,1.})
        {
            add(side<0 ? "Left main gear mass" : "Right main gear mass",gear*.42,
                {side*(wide ? 5.25 : 3.66),wide ? 1.9 : 1.2,wide ? 1.35 : .44},{wide ? 4.5 : 1.2,wide ? 3.0 : 1.8,wide ? 6. : 1.6});
            add(side<0 ? "Left inboard engine" : "Right inboard engine",engine,
                {side*(wide ? 14.85 : 5.82),wide ? 3.25 : 1.71,wide ? -6. : -5.9},{wide ? 3.0 : 1.8,wide ? 3.0 : 1.8,wide ? 4.6 : 2.65});
            if (wide)
                add(side<0 ? "Left outboard engine" : "Right outboard engine",engine,
                    {side*26.42,4.4,-6.},{3,3,4.6});
        }
        const double fuelLimit=spec.wingFuel+spec.centreFuel+spec.trimFuel;
        const double required=std::max(0.,mass-spec.zeroFuelReference);
        if (required>fuelLimit)
        {
            load.status="Required fuel exceeds capacity";
            return load;
        }
        load.fuel=std::min(fuelLimit,std::max(required,extra*(distribution==Distribution::WingFuel ? .82 : .62)));
        load.payload=extra-load.fuel;
        const double centre=distribution==Distribution::WingFuel ? std::min(spec.centreFuel,std::max(0.,load.fuel-spec.wingFuel)) :
            std::min(spec.centreFuel,load.fuel*.16);
        const double trim=std::min(spec.trimFuel,std::max(0.,load.fuel-centre-spec.wingFuel));
        const double inWings=load.fuel-centre-trim;
        if (inWings>spec.wingFuel+1e-6)
        {
            load.status="Selected fuel distribution exceeds wing capacity";
            return load;
        }
        add("Left usable wing fuel",inWings*.5,{-wx*.76,wide ? 5.15 : 3.22,wide ? -3.0 : -1.7},{wide ? 23. : 10.,1.1,wide ? 8. : 4.0},true);
        add("Right usable wing fuel",inWings*.5,{wx*.76,wide ? 5.15 : 3.22,wide ? -3.0 : -1.7},{wide ? 23. : 10.,1.1,wide ? 8. : 4.0},true);
        add("Usable centre fuel estimate",centre,{0,wide ? 4.8 : 2.65,wide ? -5. : -1.7},{wide ? 6. : 3.1,1.05,wide ? 8. : 4.},true);
        add("Usable trim fuel estimate",trim,{0,8.85,26.5},{10.,.7,3.4},true);
        const double cabin=load.payload*.81;
        const double cargo=load.payload-cabin;
        const double z=(wide ? -4.8 : -1.8)+bias*(wide ? 6.8 : 3.9);
        add("Main deck payload",wide ? cabin*.65 : cabin,{lateral,wide ? 5.1 : 4.05,z},
            {wide ? 5.7 : 3.13,1.35,spec.length*.64},true);
        if (wide)
            add("Upper deck payload",cabin*.35,{lateral,7.85,z+.5},{5.2,1.3,spec.length*.56},true);
        add("Cargo payload",cargo,{lateral*.3,wide ? 2.7 : 2.5,z+2.5},{wide ? 4.5 : 2.7,1.1,spec.length*.46},true);
    }
    load.state=aggregate(load.components);
    if (!load.state || std::abs(load.state->mass-mass)>1e-7)
    {
        load.state.reset();
        load.status="Inconsistent component inventory";
    }
    else if (load.state->cg.z<spec.forwardZ || load.state->cg.z>spec.aftZ)
        load.status="Outside provisional CG screen";
    return load;
}
}
