#pragma once
#include <cmath>

// Display only. SpringModel stores radians modulo 360 radians and exposes degrees.
// Recover the signed increment before reducing display phase by whole turns.
namespace AudiPresentation {
struct Pose {
    double spin, travel, steer;
};
struct Pair {
    const void* key=nullptr;
    Pose start{}, end{};
    double raw=0;
    void capture(const void* wheel, Pose value, bool before){
        constexpr double period=360.*180./3.14159265358979323846;
        const double angle=value.spin;
        if(key==wheel)
            value.spin=end.spin+std::remainder(angle-raw,period);
        key=wheel;
        raw=angle;
        if(before){
            value.spin=std::remainder(value.spin,360.);
            start=value;
        }
        end=value;
    }
    Pose sample(double t) const {
        return {start.spin+t*(end.spin-start.spin),
                start.travel+t*(end.travel-start.travel),
                start.steer+t*(end.steer-start.steer)};
    }
};
struct Wheels {
    const void* owner=nullptr;
    Pair pairs[4]{};
};
inline thread_local Wheels wheels;
inline thread_local const void* drawingBody=nullptr;
inline thread_local double fraction=1;
struct Scope {
    const void* old=drawingBody;
    double previous=fraction;
    Scope(const void* body,double t){drawingBody=body;fraction=t;}
    ~Scope(){drawingBody=old;fraction=previous;}
};
template<class Spring> Pose pose(Spring& s){
    return {s.wheelAnglePosition(),s.displacementDistance(),s.getSteeringAngle()};
}
template<class Spring> Pose display(Spring& s){
    if(drawingBody && drawingBody==wheels.owner)
        for(const auto& p:wheels.pairs)
            if(p.key==&s)return p.sample(fraction);
    return pose(s);
}
}
