#pragma once
#include "../BrakeStudy.h"
#include <cstdio>

inline int testBrakeStudy(){
    int errors=0;
    auto check=[&](const char* name,double error,double tolerance=1.e-7){
        const bool pass=std::abs(error)<=tolerance;
        std::printf("%s,%.14g,%d\n",name,error,int(pass));
        errors+=!pass;
    };
    std::puts("test,error,pass");
    check("disabled",BrakeStudy::active!=nullptr || WheelDynamics::active!=nullptr);
    constexpr double r=.35577,m=1833.5,g=9.80665;
    const Matrix3x3D I(3612.6822,0,0,0,4784.15374,0,0,0,1171.47155);
    check("spring_proxy",.5*(358+358+231+243)-595);
    for(double inertia:{1.1,1.6,2.,2.3,18.827}){
        const double ratio=1+4*inertia/(r*r*m);
        const double entry2=g*15*(1+4/ratio);
        check("loop_energy",.5*m*ratio*(entry2-g*15)-m*g*30);
        for(int sign:{-1,1}){
            WheelDynamics::Patch p;
            p.omega=12*sign;p.inertia=inertia;p.brake=inertia*8;
            p.axle(.5);check("alpha",p.omega-8*sign);
            p.axle(1);check("stop",p.omega);
            p.axle(.25);check("lock",p.omega);
            check("heat",p.heat-inertia*72);
            p.drive=inertia*2*sign;p.brake=0;
            p.axle(.5);check("release",p.omega-sign);
        }
    }
    for(int method:{1,4,5,6,7})for(int hz:{30,60,120,240,480,960})
    for(double v:{-25.,0.,25.})for(int order:{0,1}){
        const double dt=1./hz;
        WheelDynamics::Set set;
        set.method=WheelDynamics::Method::Hold;
        set.reverse=order!=0;set.demand=1;
        BrakeStudy::Policy policy;
        BrakeStudy::Scope guard(&policy);
        policy.mode=method;policy.front=.65;
        for(int k=0;k<4;++k){
            auto& p=set.append();
            p.arm={k%2?.8:-.8,-.8,k<2?-1.199:1.65414};
            p.t={0,0,-1};p.s={1,0,0};
            p.velocity={v*.05,0,-v};
            p.radius=r;p.inertia=1.6;p.mu=.267949;
            p.normal=k==3?0:6000;
            p.omega=v/r;
        }
        policy.solve(set,m,I.Inverse(),dt);
        double demand=0,work=0,delta=0;
        Vector3D impulse{},torque{};
        for(const auto& p:set.points){
            demand+=p.brake;
            const auto j=p.t*p.x+p.s*p.y;
            impulse+=j;torque+=p.arm^j;
            delta+=p.velocity*j+.5*p.inertia*(p.omega*p.omega-p.initial*p.initial);
            work+=p.work-p.heat;
            check("disk",std::max(0.,j.Magnitude()-p.mu*p.normal*dt));
            check("angular",p.inertia*(p.omega-p.initial)+p.brakeImpulse+p.radius*p.x);
            check("finite",std::max(0.,std::abs(p.brakeImpulse)-p.brake*dt));
        }
        delta+=.5*((impulse*impulse)/m+torque*(I.Inverse()*torque));
        check("closure",delta-work);
        check("passivity",std::max(0.,delta));
        check("total",demand-.25*m*g*r);
    }
    check("reset",BrakeStudy::active!=nullptr);
    return errors?1:0;
}
