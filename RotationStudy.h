#pragma once
#include "RigidBody.h"
#include <cmath>

// One calibration thread or a scoped laboratory step. No per-vehicle history.
namespace RotationStudy {
using V=Vector3D;
using Q=QuarternionD;
using M=Matrix3x3D;
struct State { V w; Q q; };
struct Step {
    int iterations=0;
    bool failed=false, torqueLimit=false, rateLimit=false;
    double rawNorm=1;
};
inline int startupMethod=0;
inline thread_local int method=startupMethod;
inline thread_local Step* sample=nullptr;
inline thread_local bool singleImpact=false;
struct Scope {
    int old=method;
    Step* previous=sample;
    explicit Scope(int m,Step* out=nullptr){method=m;sample=out;}
    ~Scope(){method=old;sample=previous;}
    Scope(const Scope&)=delete;
};
inline Q unit(Q q){q.Normalize();return q;}
inline Q rotation(V angle){
    const double a=angle.Magnitude()*.5;
    Q q;
    q.n=std::cos(a);
    q.v=angle*(a<1e-6?.5-a*a/12:std::sin(a)/ (2*a));
    return q;
}
inline V rate(const M& I,const M& inv,V w,V torque){
    return inv*(torque-(w^(I*w)));
}
// External moment sampled once in the initial body basis. R5 instead
// holds the corresponding inertial torque throughout the interval.
inline State advance(int mode,State s,const M& I,const M& inv,V torque,double h,Step& stats){
    const auto w=s.w;
    const auto q=s.q;
    auto rhs=[&](State z)->State{
        ++stats.iterations;
        return {rate(I,inv,z.w,torque),(z.q*z.w)*.5};
    };
    auto shift=[&](State k,double a)->State{return {w+k.w*a,q+k.q*a};};
    if(mode<=3){
        const auto a=rhs(s);
        if(mode==1)return shift(a,h);
        const auto b=rhs(shift(a,h*.5));
        if(mode==2)return shift(b,h);
        const auto c=rhs(shift(b,h*.5)),d=rhs(shift(c,h));
        return shift({a.w+2.*(b.w+c.w)+d.w,a.q+(b.q+c.q)*2.+d.q},h/6);
    }
    if(mode==7){
        auto v=w+rate(I,inv,w,torque)*h;
        stats.iterations=1;
        return {v,q*rotation(v*h)};
    }
    const bool inertial=mode==5;
    const auto halfway=inertial?QVRotate(q,I*w+torque*(.5*h)):V{};
    V mid=w;
    for(int i=0;i<24;++i){
        ++stats.iterations;
        const V next=inertial?inv*QVRotate(~unit(q*rotation(mid*(.5*h))),halfway)
                             :w+rate(I,inv,mid,torque)*(.5*h);
        const double change=(mid-next).Magnitude();
        mid=next;
        if(change<=2e-14*(1+mid.Magnitude()))break;
        if(i==23)stats.failed=true;
    }
    if(inertial){
        auto end=unit(q*rotation(mid*h));
        return {inv*QVRotate(~end,QVRotate(q,I*w+torque*h)),end};
    }
    // The Cayley rotation exactly transports midpoint body momentum
    // in the free problem, up to nonlinear solve and roundoff.
    return {mid*2.-w,mode==4?q+(q*mid)*(.5*h):q*rotation(mid*h)};
}
}
