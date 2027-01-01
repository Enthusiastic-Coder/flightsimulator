#pragma once
#include "PhysicsMath.h"
#include "SimulationTiming.h"

namespace SimulationTiming {
using namespace PhysicsMath;
struct Pose {
    V x{0.};
    Q q{1.,0.,0.,0.};
};
inline Pose mixPose(const Pose& a,const Pose& b,double alpha){
    const auto t=std::clamp(alpha,0.,1.);
    Q q=glm::dot(a.q,b.q)<0.?-b.q:b.q;
    return {a.x+t*(b.x-a.x),glm::normalize(glm::slerp(a.q,q,t))};
}
struct Pair {
    Pose before,after;
    bool valid=false;
    void publish(Pose a,Pose b){
        before=a;after=b;
        valid=finite(a.x) && finite(b.x) && glm::length(b.x-a.x)<25. &&
              std::abs(glm::dot(a.q,b.q))>.975 &&
              std::abs(glm::length(a.q)-1)<1e-8 && std::abs(glm::length(b.q)-1)<1e-8;
    }
    Pose sample(double t)const{return valid?mixPose(before,after,t):after;}
};
struct Presentation {
    const void* body=nullptr;
    Pair vehicle,camera;
    void clear(){*this={};}
};
inline thread_local Presentation presentation;
// Read only during rendering. No substitution into body or camera state.
inline thread_local const void* drawing=nullptr;
struct DrawScope {
    const void* old=drawing;
    explicit DrawScope(const void* body){drawing=body;}
    ~DrawScope(){drawing=old;}
};
inline bool draws(const void* body){
    return body && body==drawing && body==presentation.body && presentation.vehicle.valid;
}
}
