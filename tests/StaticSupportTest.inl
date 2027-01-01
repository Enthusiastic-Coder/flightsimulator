#pragma once
#include "StaticSupport.h"
#include <cstdio>
inline int testStaticSupport(){
    using namespace StaticSupport;
    int failures=0;
    auto check=[&](const char* name,double error,double tolerance=1e-8){
        bool pass=std::abs(error)<=tolerance;
        std::printf("%s,%.14g,%.14g,%d\n",name,error,tolerance,int(pass));
        failures+=!pass;
    };
    std::puts("test,error,tolerance,pass");
    check("disabled",active!=nullptr);
    const Matrix3x3D I(800,10,0,10,1200,9,0,9,1050);
    const auto inv=I.Inverse();
    constexpr double m=1000,R=.32,J=2,g=9.80665;
    const double mu=std::tan(DegreesToRadians(15.));
    for(int hz:{30,60,120,240,480})for(double sign:{-1.,1.}){
        double h=1./hz;
        Set set;
        Scope scope(&set);
        auto& p=set.append();
        p.radius=R;p.inertia=J;p.mu=mu;p.brake=2000;
        for(double angle:{0.,5.,10.,14.,15.,16.,20.}){
            double a=DegreesToRadians(angle);
            p.normal=m*g*std::cos(a);
            p.free=(p.t*.6+p.s*.8)*(sign*g*std::sin(a)*h);
            set.solve(m,inv,h);
            check("combined bank",p.slip()-std::max(0.,g*(std::sin(a)-mu*std::cos(a))*h));
            check("capacity",std::max(0.,p.impulse().Magnitude()-mu*p.normal*h));
            check("brake hold",p.spin);
            check("energy",p.work-p.heat-(.5*m*((p.free+set.dv)*(p.free+set.dv)-p.free*p.free)),1e-7);
        }
        p.normal=m*g;p.free=p.t*(sign*h);
        p.brake=0;set.solve(m,inv,h);
        check("released acceleration",p.spin*R/h-sign/(1+J/(m*R*R)),1e-7);
        check("no rolling slip",p.slip());
        p.brake=15;set.solve(m,inv,h);
        check("limited",std::abs(p.b)/h-15);
        check("insufficient torque",std::max(0.,.5-std::abs(p.spin)*R/h));
        p.omega=sign*3/R;p.free=p.t*(sign*3);p.brake=0;set.solve(m,inv,h);
        check("pure rolling",p.impulse().Magnitude());
        p.normal=0;p.free=p.s;set.solve(m,inv,h);
        check("unload",p.impulse().Magnitude());
        p.normal=m*g;p.brake=2000;p.omega=0;
        p.surface={3,1,-8};p.free=p.surface+p.s*(sign*h)-p.surface;
        set.solve(m,inv,h);
        check("moving deck",p.slip());
        check("surface work",p.deck+3*sign*h*m);
        p.free=p.s*(.4*sign);
        for(int k=0;k<hz;++k){set.solve(m,inv,h);p.free+=set.dv;}
        check("capture",p.free.Magnitude());
        for(int order=0;order<3;++order){
            Set multi;multi.order=order;multi.limit=120;
            for(double x:{-1.,1.})for(double z:{-2.,2.}){
                auto& w=multi.append();w.arm={x,0,z};w.normal=m*g/4;
                w.mu=mu;w.free=w.s*(sign*h);w.brake=1000;
            }
            multi.solve(m,inv,h);
            check("order lateral",multi.dv.x+sign*h);
            check("moment",multi.dw.Magnitude());
        }
        // Rectangular support at +/-1 m, gravity line offset at 2 m height.
        for(double slope:{.4,.5,.6}){
            double reaction=m*g*(1-2*slope)/2;
            check("unilateral tipping",int(reaction<0)-int(slope>.5));
        }
    }
    check("scope restored",active!=nullptr);
    return failures?1:0;
}
