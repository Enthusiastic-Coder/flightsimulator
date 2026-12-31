#pragma once
#include "WheelStudy.h"
#include <stdexcept>

// Opt-in Audi calibration only. Positive omega rolls along t. All inputs
// and impulses use the same frozen body basis. No wheel mass is added.
class SpringModel;
namespace WheelDynamics {
enum class Method { Finite, Tensor, Disk, Sequential, Hold };
struct Patch {
    SpringModel* spring=nullptr;
    Vector3D arm{},t{},s{},velocity{};
    double radius=0,inertia=0,normal=0,mu=0,omega=0,drive=0,brake=0;
    double x=0,y=0,heat=0,input=0,work=0,brakeImpulse=0,peak=0;
    double requestX=0,requestY=0,maxGain=0,freeSpeed=0,side=0,initial=0;
    double energy() const { return .5*inertia*omega*omega; }
    // Axle operator split. Clip the angular impulse at rest and use
    // midpoint spin, including the final fractional braking interval.
    void axle(double h) {
        const double start=omega;
        omega+=drive*h/inertia;
        input+=drive*h*(start+omega)*.5;
        const double before=omega;
        omega=WheelStudy::brake(before,brake*h/inertia);
        const double b=(before-omega)*inertia;
        brakeImpulse+=b;
        heat+=b*(before+omega)*.5;
    }
};
struct Set {
    Patch points[4];
    int count=0;
    Method method=Method::Sequential;
    double scale=1,demand=0,acceleration=0;
    bool reverse=false;
    using Observer=void(*)(const Patch&,double);
    Observer observe=nullptr;
    Patch& append(){
        if(count>=4) throw std::runtime_error("wheel lab capacity");
        points[count]=Patch{};
        return points[count++];
    }
    int slices() const { return method>=Method::Sequential?4:1; }
    void solve(double mass,const Matrix3x3D& inv,double dt) {
        Vector3D dv{},dw{};
        const int steps=slices();
        const double h=dt/steps;
        for(int i=0;i<count;++i){
            auto& p=points[i];
            if(!(p.inertia>0 && p.radius>0 && p.brake>=0 && mass>0 && dt>0))
                throw std::runtime_error("invalid wheel data");
            p.initial=p.omega;
            p.freeSpeed=p.t*p.velocity;
            p.side=p.s*p.velocity;
        }
        for(int k=0;k<steps;++k) for(int i=0;i<count;++i) {
            auto& p=points[(reverse!=(k%2!=0))?count-1-i:i];
            const double prior=p.brakeImpulse;
            p.axle(h);
            // The remaining angular budget can oppose contact torque at
            // rest. A stationary brake transmits torque without doing work.
            const double hold=method==Method::Hold && p.omega==0 ?
                std::max(0.,p.brake*h-std::abs(p.brakeImpulse-prior))/p.radius:0.;
            const double limit=p.normal*p.mu*h;
            if(!(limit>0))continue;
            const auto v=p.velocity+dv+(dw^p.arm);
            const double u=v*p.t-p.radius*p.omega, lateral=v*p.s;
            const auto a=p.arm^p.t,b=p.arm^p.s;
            const double spin=p.radius*p.radius/p.inertia;
            const double xx=1/mass+a*(inv*a)+spin,yy=1/mass+b*(inv*b),xy=a*(inv*b);
            // Preserve the 4F-C lateral relaxation. The longitudinal
            // compliance term makes the response finite near rolling.
            const double proxy=9.80665/p.normal;
            const double kx=(method==Method::Finite?proxy+spin:xx)+proxy*.001/h;
            const double ky=std::max(yy,proxy*.008/h);
            double j=-u/kx,l=-lateral/ky;
            if(hold>0){
                const double locked=std::abs(u)/(kx-spin);
                j=-std::copysign(locked<=hold?locked:(std::abs(u)+spin*hold)/kx,u);
                // At full lock the sliding disk opposes the patch velocity.
                if(hold>=limit && std::hypot(j,l)>limit){
                    const double speed=std::hypot(u,lateral);
                    const double gain=std::min(limit/speed,1/std::max(kx-spin,ky));
                    j=-gain*u;l=-gain*lateral;
                }
            }
            p.requestX+=j;p.requestY+=l;
            if(method>=Method::Disk){
                const double ratio=limit/std::max(limit,std::hypot(j,l));
                j*=ratio;l*=ratio;
            } else {
                j=std::clamp(j,-limit,limit);
                l=std::clamp(l,-limit,limit);
            }
            const double held=std::clamp(j,-hold,hold);
            const double freeJ=j-held;
            const double q=j*j*(xx-spin)+2*j*l*xy+l*l*yy+freeJ*freeJ*spin;
            p.brakeImpulse-=p.radius*held;
            const double w=j*u+l*lateral+.5*q;
            p.maxGain=std::max(p.maxGain,w);
            p.work+=w;
            p.x+=j;p.y+=l;
            p.peak=std::max(p.peak,std::hypot(j,l)/limit);
            p.omega-=p.radius*freeJ/p.inertia;
            if(method>=Method::Sequential){
                const auto impulse=p.t*j+p.s*l;
                dv+=impulse/mass;
                dw+=inv*(p.arm^impulse);
            }
        }
        // Simultaneous independent proposals still see the other loads
        // in the delivered energy. Assign half each pair's cross term.
        if(method<Method::Sequential)for(int i=0;i<count;++i){
            auto& p=points[i];
            const auto j=p.t*p.x+p.s*p.y;
            for(int l=0;l<count;++l)if(l!=i){
                const auto& other=points[l];
                const auto z=other.t*other.x+other.s*other.y;
                p.work+=.5*((j*z)/mass+(p.arm^j)*(inv*(other.arm^z)));
            }
            p.maxGain=std::max(p.maxGain,p.work);
        }
        for(int i=0;i<count;++i)if(!std::isfinite(points[i].omega+points[i].work+points[i].heat))
            throw std::runtime_error("nonfinite wheel response");
    }
};
inline thread_local Set* active=nullptr;
struct Scope {
    Set* prior=active;
    explicit Scope(Set* next){active=next;}
    ~Scope(){active=prior;}
};
}
