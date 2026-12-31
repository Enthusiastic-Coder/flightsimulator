#pragma once
#include <algorithm>
#include <cmath>
#include <jibbs/vector/vector3.h>
#include <jibbs/math/Quarternion.h>

// Only a synchronous validation run can select an alternate solver.
namespace WheelStudy {
enum Mode { Reference, FrameOnly, DiskOnly, FrameDisk, Relaxed, Coupled };
inline thread_local Mode mode=Reference;
struct Basis {
    Vector3D n,t,s;
    bool valid=false;
    Basis(Vector3D normal,Vector3D forward) {
        auto usable=[](Vector3D v){return std::isfinite(v*v) && v*v>1.e-18;};
        valid=usable(normal);
        n=valid?normal.Unit():Vector3D(0,1,0);
        auto d=forward-n*(forward*n);
        if(!usable(d)){
            valid=false;
            d=(std::abs(n.x)<.8?Vector3D(1,0,0):Vector3D(0,1,0))^n;
        }
        t=d.Unit();
        s=t^n;
    }
};
inline double slip(double v,double u) {return (u-v)/std::max({std::abs(v),std::abs(u),.25});}
inline double angle(double v,double side){return std::atan2(side,std::max(.25,std::abs(v)));}
inline double brake(double u,double change) {
    return u-std::copysign(std::min(std::abs(u),std::max(0.,change)),u);
}
struct Solution {
    double x=0,y=0,u=0,brakeJ=0;
};
// u is positive for forward rotation. J/R² follows the legacy spin step.
inline Solution solve(double v,double side,double u,double load,double mu,double dt,
                      double spinMass,bool lock,Mode model) {
    Solution out{0,0,u,0};
    if(!(load>0 && dt>0 && spinMass>0 && mu>0) ||
       !std::isfinite(v+side+u+load+mu+dt+spinMass))return out;
    const double cap=load*mu,m=load/9.80665;
    const double h=model>=Relaxed?std::max(.008,dt):dt;
    const double du=u-v;
    out.y=-std::clamp(m*side/h,-cap,cap);
    out.x=std::clamp(m*(lock?-v:du)/h,-cap,cap);
    if(model==Coupled) {
        // Full brake holds the axle at zero. Free rolling exchanges a
        // bounded impulse with the wheel instead of prescribing its speed.
        if(lock)out.brakeJ=.5*spinMass*u*u;
        else out.x=du/(dt*(1/spinMass+1/m));
    }
    if(model>=FrameDisk){
        const double scale=cap/std::max(cap,std::hypot(out.x,out.y));
        out.x*=scale;
        out.y*=scale;
    }
    out.u=model==Coupled?(lock?0:u-dt*out.x/spinMass):
        u-std::clamp(du,-dt*cap/spinMass,dt*cap/spinMass);
    return out;
}
struct Sample {
    double dt=0,v=0,w=0,vn=0,u=0,end=0,x=0,y=0,n=0,cap=0,m=0,elastic=0;
    double brakeJ=0,slipJ=0,rollJ=0;
};
using Observer=void(*)(const void*,const Sample&);
inline thread_local Observer observer=nullptr;
}
