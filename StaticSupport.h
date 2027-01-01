#pragma once
#include "AircraftWheelContact.h"
#include <algorithm>
#include <functional>
#include <cmath>
#include <stdexcept>
#include <jibbs/math/MathSupport.h>
#include <jibbs/matrix/Matrix3x3.h>

class SpringModel;

// Calibration only. SI, body basis, velocities after continuous forces.
// Each patch owns one spin coordinate. Normal impulses are prescribed.
namespace StaticSupport {
struct Patch {
    SpringModel* spring=nullptr;
    AircraftWheel::Contact* contact=nullptr;
    Vector3D arm{},t{0,0,-1},s{1,0,0},free{},surface{};
    double radius=1,inertia=1,omega=0,normal=0,mu=0,brake=0,drive=0;
    double x=0,y=0,b=0,spin=0,ux=0,uy=0,request=0,work=0,heat=0,deck=0;
    Vector3D impulse() const {return t*x+s*y;}
    double slip() const {return std::hypot(ux,uy);}
};
struct Set {
    Patch points[8];
    int count=0,iterations=0,limit=48,order=0;
    double demand=1,bias=.58,residual=0;
    Vector3D dv{},dw{};
    std::function<void(const Set&,double)> observe;
    Patch& append(){
        if(count==8)throw std::runtime_error("static support contact capacity");
        points[count]=Patch{};
        return points[count++];
    }
    void solve(double mass,const Matrix3x3D& inv,double h){
        if(!(mass>0 && h>0))throw std::runtime_error("invalid static support step");
        dv.Reset();dw.Reset();
        struct Block {Vector3D a,b; double xx,xy,yy,cap,budget,spin;};
        Block block[8];
        for(int i=0;i<count;++i){
            auto& p=points[i];
            if(!(p.radius>0 && p.inertia>0 && p.normal>=0 && p.mu>=0 && p.brake>=0))
                throw std::runtime_error("invalid static wheel inputs");
            const auto a=p.arm^p.t,b=p.arm^p.s;
            block[i]={a,b,1/mass+a*(inv*a),a*(inv*b),1/mass+b*(inv*b),
                      p.mu*p.normal*h,p.brake*h,p.omega+p.drive*h/p.inertia};
            p.x=p.y=0;
        }
        // Exact 2D block minimisation. Eliminate the bounded brake impulse
        // first, then solve the disk multiplier in the effective mass metric.
        iterations=0;
        for(int pass=0;pass<limit;++pass){
            residual=0;
            for(int j=0;j<count;++j){
                int i=order==1?count-1-j:order==2?(j+1)%count:j;
                auto& p=points[i]; const auto& k=block[i];
                const auto v=p.free+dv+(dw^p.arm);
                const double u=v*p.t-k.xx*p.x-k.xy*p.y;
                const double w=v*p.s-k.xy*p.x-k.yy*p.y;
                double x=0,y=0;
                auto trial=[&](double lambda){
                    const double a=k.xx+lambda,b=k.yy+lambda;
                    const double schur=a-k.xy*k.xy/b;
                    const double rhs=k.xy*w/b-u;
                    x=rhs/schur;
                    const double axle=p.inertia*k.spin-p.radius*x;
                    if(std::abs(axle)>k.budget)
                        x=(rhs+p.radius*(k.spin-std::copysign(k.budget,axle)/p.inertia))/
                          (schur+p.radius*p.radius/p.inertia);
                    y=(-w-k.xy*x)/b;
                    return std::hypot(x,y);
                };
                p.request=trial(0);
                if(k.cap<=0)x=y=0;
                else if(p.request>k.cap){
                    double lo=0,hi=std::hypot(u-p.radius*std::copysign(
                        std::max(0.,std::abs(k.spin)-k.budget/p.inertia),k.spin),w)/k.cap;
                    for(int n=0;n<44;++n){
                        double mid=(lo+hi)*.5;
                        if(trial(mid)>k.cap)lo=mid;else hi=mid;
                    }
                    trial(hi);
                }
                const double dx=x-p.x,dy=y-p.y;
                dv+=(p.t*dx+p.s*dy)/mass;
                dw+=inv*(k.a*dx+k.b*dy);
                residual=std::max(residual,std::hypot(k.xx*dx+k.xy*dy,k.xy*dx+k.yy*dy));
                p.x=x;p.y=y;
                p.b=std::clamp(p.inertia*k.spin-p.radius*x,-k.budget,k.budget);
                p.spin=k.spin-(p.radius*x+p.b)/p.inertia;
            }
            ++iterations;
            if(residual<1e-11)break;
        }
        for(int i=0;i<count;++i){
            auto& p=points[i];
            auto v=p.free+dv+(dw^p.arm);
            p.ux=v*p.t-p.radius*p.spin;p.uy=v*p.s;
            // Midpoint identity includes every cross-wheel term via final v.
            p.work=.5*(p.impulse()*(p.free+v)-p.x*p.radius*(block[i].spin+p.spin));
            p.heat=.5*p.b*(block[i].spin+p.spin);
            p.deck=p.impulse()*p.surface;
        }
        if(observe)observe(*this,h);
    }
};
inline thread_local Set* active=nullptr;
struct Scope {
    Set* saved=active;
    explicit Scope(Set* set){active=set;}
    ~Scope(){active=saved;}
    Scope(const Scope&)=delete;
};
}
