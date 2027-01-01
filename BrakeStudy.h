#pragma once
#include "WheelDynamics.h"
#include "AntiLock.h"
#include "StaticSupport.h"

// One configuration per isolated run. Assumes the four equal-radius Audi
// wheels. Positive omega corresponds to forward rolling. No yaw feedback.
namespace BrakeStudy {
struct Policy {
    int mode=1,iterations=0;
    double front=.58,leftGrip=1,rightGrip=1;
    double weight[4]{},lateral[4]{};
    bool primed=false;
    double netGain=0,spinReaction=0;
    int calls=0;
    AntiLock::Controller* control=nullptr;

    void distribute(WheelDynamics::Set& set,double mass,double dt) {
        const double alpha=-std::expm1(-dt/.04);
        double sums[2]{};
        for(int i=0;i<set.count;++i){
            auto& p=set.points[i];
            p.mu*=p.arm.x<0?leftGrip:rightGrip;
            const double cap=p.mu*p.normal;
            // Prior lateral reaction is a lagged estimate, not a measured
            // slip controller. A lifted wheel retains its axle brake.
            double target=std::sqrt(std::max(0.,cap*cap-lateral[i]*lateral[i]));
            weight[i]=primed?weight[i]+alpha*(target-weight[i]):target;
            sums[p.arm.z<0?0:1]+=weight[i];
        }
        primed=true;
        double sum=sums[0]+sums[1];
        for(int i=0;i<set.count;++i){
            auto& p=set.points[i];
            const int axle=p.arm.z<0?0:1;
            double share=.5*(axle?1-front:front);
            if(sum>1.e-6 && (mode==4 || mode==5)){
                const double desired=(mode==4?.5*sums[axle]:weight[i])/sum;
                // 20% fixed hydraulic contribution limits any corner
                // to 85% and keeps a finite spin brake during lift.
                share=.05+.8*desired;
            }
            p.brake=set.demand*mass*9.80665*.25*p.radius*share;
        }
    }
    void solve(WheelDynamics::Set& set,double m,const Matrix3x3D& inv,double dt) {
        if(control){
            for(int i=0;i<set.count;++i){
                auto& p=set.points[i];
                p.mu*=p.arm.x<0?leftGrip:rightGrip;
            }
            control->update(set,m,dt,front);
        }else distribute(set,m,dt);
        if(mode!=7){
            set.solve(m,inv,dt);
            iterations=set.slices();
        }else{
            // Experimental maximum-dissipation comparator. Retain 4F-E's
            // prescribed normals and solve finite brake and grip together.
            StaticSupport::Set block;
            block.order=set.reverse?1:0;
            for(int i=0;i<set.count;++i){
                auto& p=set.points[i];
                auto& a=block.append();
                a.arm=p.arm;a.free=p.velocity;a.t=p.t;a.s=p.s;
                a.normal=p.normal;a.mu=p.mu;a.brake=p.brake;
                a.radius=p.radius;a.inertia=p.inertia;a.drive=p.drive;
                a.omega=p.omega;
            }
            block.solve(m,inv,dt);
            iterations=block.iterations;
            for(int i=0;i<set.count;++i){
                auto& p=set.points[i];
                const auto& a=block.points[i];
                p.initial=p.omega;p.freeSpeed=p.velocity*p.t;p.side=p.velocity*p.s;
                p.input=p.drive*dt*(p.initial+.5*p.drive*dt/p.inertia);
                p.omega=a.spin;p.x=a.x;p.y=a.y;p.brakeImpulse=a.b;
                p.work=a.work;p.heat=a.heat;
                p.peak=a.normal*a.mu>0?std::hypot(a.x,a.y)/(a.normal*a.mu*dt):0;
                // Only the norm of the unconstrained proposal is retained.
                p.requestX=a.request;
            }
        }
        double net=0;
        Vector3D dh{};
        for(int i=0;i<set.count;++i){
            const auto& p=set.points[i];
            lateral[i]=p.y/dt;
            net+=p.work-p.heat;
            dh+=p.s*(p.inertia*(p.omega-p.initial));
        }
        // This is the missing chassis angular impulse under the frozen
        // axis approximation. Do not silently correct the historical body.
        spinReaction+=dh.Magnitude();
        netGain=std::max(netGain,net);
        ++calls;
    }
};
inline thread_local Policy* active=nullptr;
struct Scope {
    Policy* prior=active;
    explicit Scope(Policy* p){active=p;}
    ~Scope(){active=prior;}
};
}
