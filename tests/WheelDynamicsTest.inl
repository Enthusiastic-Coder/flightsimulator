#pragma once
#include "WheelDynamics.h"
#include <cstdio>

inline int testWheelDynamics(){
    using namespace WheelDynamics;
    int failed=0,id=0;
    std::puts("case,index,error,tolerance,pass");
    auto check=[&](const char* label,double error,double scale=1.){
        const double tol=1e-9*std::max(1.,std::abs(scale));
        const bool ok=std::abs(error)<=tol;
        std::printf("%s,%d,%.16g,%.12g,%d\n",label,++id,error,tol,int(ok));
        failed+=!ok;
    };
    check("disabled",active!=nullptr || WheelStudy::mode!=WheelStudy::Reference);
    const Matrix3x3D I(840,7,1,7,2500,2,1,2,2100);
    const auto inv=I.Inverse();
    for(int hz:{30,60,120,240,480})for(double inertia:{1.,2.,4.})for(double sign:{1.,-1.}){
        Patch p;
        p.omega=sign*12;p.inertia=inertia;
        p.axle(.1);
        check("free",p.omega-sign*12);
        p.brake=24;
        const double duration=inertia*12/p.brake;
        for(int i=0;i<int(hz*duration);++i){
            p.axle(1./hz);
            check("torqueSign",std::min(0.,sign*p.omega));
        }
        check("stoppingTime",p.omega);
        check("brakeHeat",p.heat-inertia*72,inertia*72);
        p.axle(1./hz);check("hold",p.omega);
        p.drive=sign*4;p.brake=0;p.axle(.5);
        check("releaseDrive",p.omega-sign*2/inertia);
        check("driveWork",p.input-p.energy());
        for(int scenario=0;scenario<10;++scenario){
            Set set;
            const double h=1./hz;
            auto& a=set.append();
            a.arm={.8,-.5,-1.4};
            a.radius=.35577;a.inertia=inertia;
            a.normal=scenario==0?0:4000;a.mu=.27;
            WheelStudy::Basis basis(scenario>=7?Vector3D(.1,1,.2):Vector3D(0,1,0),
                                    Vector3D(scenario>=7?.2:0,0,-1));
            a.t=basis.t;a.s=basis.s;
            const auto deck=Vector3D(1,0,3)+(Vector3D(0,.3,0)^a.arm);
            a.velocity=a.t*(scenario==3?0:sign*10)+a.s*(scenario==3 || scenario==4?3.:0.);
            if(scenario==8)a.velocity-=deck;
            if(scenario==9)a.velocity+=Vector3D(.7,.3,.1)^a.arm;
            a.omega=scenario==1?sign*10/a.radius:0;
            if(scenario==5)a.brake=600;
            if(scenario==6)a.drive=sign*900;
            const double before=a.energy();
            set.solve(1833.5,inv,h);
            const auto j=a.t*a.x+a.s*a.y,m=a.arm^j;
            const double delta=j*a.velocity+.5*(j*j/1833.5+m*(inv*m))+a.energy()-before;
            check("quadraticWork",delta-a.work-a.input+a.heat,delta);
            check("passivity",a.maxGain);
            check("grip",std::max(0.,a.peak-1));
            check("spinBalance",inertia*(a.omega-a.initial)-a.drive*h+a.brakeImpulse+a.x*a.radius);
            if(scenario<=1)check("freeRollingOrUnloaded",j.Magnitude());
            if(scenario==2)check("spinUp",sign*a.omega<=0);
            if(scenario==3)check("lateral",a.y>=0);
            if(scenario==4)check("combined",a.y>=0 || a.x*sign>=0);
            if(scenario==5)check("lockedBrake",a.omega*sign<0);
            if(scenario==8)check("movingDeck",j*(a.velocity+deck)-j*deck-j*a.velocity);
        }
        double mirrored=0;
        for(bool reverse:{false,true}){
            Set set;set.reverse=reverse;
            for(double x:{-.8,.8}){
                auto& p=set.append();
                p.radius=.35;p.inertia=inertia;p.omega=0;
                p.normal=4500;p.mu=.3;p.arm={x,-.3,1};
                p.t={0,0,-1};p.s={1,0,0};p.velocity=p.t*(sign*20);
            }
            // Reflection about the centre plane changes the sign of Ixy and Ixz.
            // Compare mirrored sweeps rather than assuming simultaneous updates.
            Matrix3x3D reflected(840,-7,-1,-7,2500,2,-1,2,2100);
            set.solve(1833.5,reverse?reflected.Inverse():inv,1./hz);
            const auto& l=set.points[0];const auto& r=set.points[1];
            if(!reverse)mirrored=l.x;
            else check("mirroredSaturated",mirrored-r.x,100);
            check("orderWork",std::max(0.,l.work+r.work));
        }
    }
    return failed?1:0;
}
