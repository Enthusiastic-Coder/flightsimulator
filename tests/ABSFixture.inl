#pragma once
#include "../BrakeStudy.h"
#include <cstdio>
#include <chrono>
namespace ABSFixture {
inline int test(bool benchmark){
    using namespace AntiLock;
    if(slip(-10,-8)!=.2 || slip(10,8)!=.2 || slip(0,0)!=0 || slip(.1,0)!=.1 || slip(-2,0)!=1)return 1;
    Channel c;
    Config cfg;
    c.valid=true;c.reference=10;c.measured=9.7;c.decide(0,cfg);
    if(c.state!=Hold)return 2;
    c.measured=0;c.decide(.01,cfg);
    if(c.state!=Release)return 3;
    c.measured=10;c.decide(.02,cfg);
    if(c.state!=Recover)return 4;
    c.reference=0;c.decide(.03,cfg);
    if(c.state!=Inactive || BrakeStudy::Policy{}.control)return 5;
    using Clock=std::chrono::steady_clock;
    std::puts("mode,hz,logic,ref,split,direction,ticks,releases,heat,gain,peak,torqueError,ns");
    const Matrix3x3D inv(1./3612.6822,0,0,0,1./4784.15374,0,0,0,1./1171.47155);
    for(int mode:{6,7})for(int hz:{150,180,240,480,960})
    for(int logic:{0,1,2})for(int ref:{0,1,2})for(int split:{0,1,-1})for(int dir:{-1,1}){
        Controller ctrl;
        ctrl.cfg.logic=logic;ctrl.cfg.reference=ref;
        BrakeStudy::Policy policy;policy.control=&ctrl;policy.mode=mode;policy.front=.65;
        const double h=1./hz,r=.35577;
        double heat=0,peak=0,error=0,omega[4]{};
        for(auto& w:omega)w=dir*15/r;
        auto start=Clock::now();
        for(int k=0;k<hz;++k){
            WheelDynamics::Set set;
            set.demand=k>=hz/10 && k<hz*9/10?1.:0.;
            set.method=WheelDynamics::Method::Hold;
            for(int i=0;i<4;++i){
                auto& p=set.append();
                p.radius=r;p.inertia=1.6;
                p.arm={i%2?.8:-.8,-.8,i>=2?1.65:-1.2};
                p.normal=i==0 && k==hz/2?0.:4500.;
                p.mu=(i%2?1:-1)==split?.1:.267949;
                p.t={0,0,-1};p.s={1,0,0};p.velocity=p.t*(dir*15.);
                p.omega=omega[i];
            }
            policy.solve(set,1833.5,inv,h);
            double sum=0;
            for(int i=0;i<4;++i){
                auto& p=set.points[i];auto& a=ctrl.wheel[i];
                if(a.pressure<0 || a.pressure>1 || p.heat< -1e-7 ||
                   std::abs(p.brakeImpulse)>p.brake*h+1e-7 ||
                   (!p.normal && (p.x || p.y || p.brake)) || p.omega*dir< -1e-6)return 6;
                sum+=a.pressure;omega[i]=p.omega;
                error=std::max(error,std::abs(p.inertia*(p.omega-p.initial)+r*p.x+p.brakeImpulse));
                heat+=p.heat;peak=std::max(peak,p.peak);
            }
            if(sum>2*set.demand+1e-8)return 7;
        }
        int cycles=0;
        for(auto& a:ctrl.wheel)cycles+=a.releases;
        auto ns=std::chrono::duration<double,std::nano>(Clock::now()-start).count()/hz;
        std::printf("%d,%d,%d,%d,%d,%d,%d,%d,%.12g,%.12g,%.12g,%.12g,%.1f\n",
                    mode,hz,logic,ref,split,dir,ctrl.ticks,cycles,heat,policy.netGain,peak,error,benchmark?ns:0.);
        if(ctrl.ticks!=100 || peak>1.001 || policy.netGain>1e-6 || error>1e-6 || heat<=0)return 8;
        if(logic && ref==0 && split && cycles==0)return 9;
        ctrl=Controller{};
        if(ctrl.ticks || ctrl.clock || ctrl.wheel[0].pressure)return 10;
    }
    return 0;
}
inline int dynamometer(){
    using namespace WheelDynamics;
    const Matrix3x3D inv(1./3612.6822,0,0,0,1./4784.15374,0,0,0,1./1171.47155);
    std::puts("mode,hz,N,v,ratio,degrees,torque,Fx,Fy,alpha,work,heat,grip,spareY");
    for(int mode:{6,7})for(int hz:{150,180,240,480,960})
    for(double n:{2000.,4500.,6500.})for(double v:{2.,10.,20.,54.})
    for(int i=0;i<=100;++i)for(double deg:{0.,.25,1.,3.,8.})for(double pedal:{0.,1.}){
        Set set;
        set.method=Method::Hold;set.demand=pedal;
        auto& p=set.append();
        p.radius=.35577;p.inertia=1.6;p.normal=n;p.mu=std::tan(3.141592653589793/12);
        p.t={0,0,-1};p.s={1,0,0};p.arm={-.80184,-.8,-1.199};
        p.velocity=p.t*v+p.s*(v*std::tan(deg*.0174532925199433));
        p.omega=(1-i*.01)*v/p.radius;
        BrakeStudy::Policy policy;policy.mode=mode;policy.front=.65;
        policy.solve(set,1833.5,inv,1./hz);
        std::printf("%d,%d,%.0f,%.0f,%.2f,%.2f,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
            mode,hz,n,v,i*.01,deg,p.brake,p.x*hz,p.y*hz,(p.omega-p.initial)*hz,p.work,p.heat,p.peak,
            std::sqrt(std::max(0.,std::pow(n*p.mu,2)-std::pow(p.x*hz,2))));
    }
    return 0;
}
}
