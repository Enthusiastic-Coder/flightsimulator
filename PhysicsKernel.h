#pragma once
#include "PhysicsMath.h"
#include "RotationStudy.h"
#include <stdexcept>
#include <cstdio>

namespace PhysicsMath {
// Process choice is immutable during a run. F11 overrides on its own thread
// only for the duration of a lab call, never across event dispatch.
inline constexpr int production=2;
inline int selected=production;
inline thread_local int local=-1;
inline bool productionKernel(){return selected>=2 && local<0;}
// Startup only. Explicit archived --math commands retain H2 arithmetic.
inline void select(int id){
    selected=id;
    backend=Backend(std::min(id,2));
    RotationStudy::startupMethod=id>=3?id:0;
    RotationStudy::method=RotationStudy::startupMethod;
}
// Hamilton sandwich preserves the norm factor and summation order of
// the existing reference-frame transform even for rounded input poses.
inline V rotateFrame(Q q,V v){
    const Q p=(q*Q(0.,v))*glm::conjugate(q);
    return {p.x,p.y,p.z};
}
inline Backend active(){return local<0?backend:Backend(local);}
struct Override{
    int old=local;
    explicit Override(int id){local=id;}
    ~Override(){local=old;}
};
inline Matrix3x3D inverse(const Matrix3x3D& I){
    if(active()==Backend::Legacy)return I.Inverse();
    const auto r=invert(toGL(I));
    if(!r.ok()){
        std::fprintf(stderr,"Rejected inertia %s scale %.17g condition %.17g\n",label(r.status),r.scale,r.condition);
        throw std::domain_error(label(r.status));
    }
    return sdk(r.inverse);
}
inline Q increment(V angle){
    double a=glm::length(angle)*.5;
    return Q(std::cos(a),angle*(a<1e-6?.5-a*a/12:std::sin(a)/(2*a)));
}
struct State { V w; Q q; };
inline State advance(int mode,V w,Q q,M I,M inv,V T,double h,RotationStudy::Step& info){
    auto f=[&](V v){return inv*(T-glm::cross(v,I*v));};
    auto der=[](Q p,V v){return (p*Q(0.,v))*.5;};
    if(mode==0 || mode==7){
        V end=w+f(w)*h;
        info.iterations=1;
        return {end,mode==0?q+der(q,end)*h:q*increment(end*h)};
    }
    if(mode<=3){
        auto eval=[&](V v,Q p){++info.iterations;return State{f(v),der(p,v)};};
        auto stage=[&](State a,double t){return eval(w+a.w*t,q+a.q*t);};
        const State a=eval(w,q);
        if(mode==1)return {w+h*a.w,q+h*a.q};
        const State b=stage(a,h*.5);
        if(mode==2)return {w+h*b.w,q+h*b.q};
        const State c=stage(b,h*.5),d=stage(c,h);
        return {w+(a.w+2.*(b.w+c.w)+d.w)*(h/6),q+(a.q+2.*(b.q+c.q)+d.q)*(h/6)};
    }
    V u=w;
    const V halfH=q*(I*w+T*(.5*h));
    for(int i=0;i<24;++i){
        ++info.iterations;
        V v=mode==5?inv*(glm::conjugate(glm::normalize(q*increment(u*(.5*h))))*halfH):w+f(u)*(.5*h);
        double error=glm::length(v-u);u=v;
        if(error<=2e-14*(1+glm::length(u)))break;
        if(i==23)info.failed=true;
    }
    if(mode==5){
        auto end=glm::normalize(q*increment(u*h));
        return {inv*(glm::conjugate(end)*(q*(I*w+T*h))),end};
    }
    return {u*2.-w,mode==4?q+der(q,u)*h:q*increment(u*h)};
}
struct Monitor {
    unsigned long long forces=0,steps=0,forceHits=0,torqueHits=0,rateHits=0;
    double forceMax=0,torqueMax=0,rateMax=0;
    void event(char kind,Vector3D requested,Vector3D applied,double h,double mass){
        std::fprintf(stderr,"LIMIT,%c,%llu,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
            kind,steps,h,mass,requested.x,requested.y,requested.z,applied.x,applied.y,applied.z);
    }
};
inline thread_local Monitor counts;
inline bool monitor=false;
inline void summary(){
    const auto& c=counts;
    std::fprintf(stderr,"SUMMARY,%llu,%llu,%llu,%llu,%llu,%.17g,%.17g,%.17g\n",
        c.forces,c.steps,c.forceHits,c.torqueHits,c.rateHits,c.forceMax,c.torqueMax,c.rateMax);
}
}
