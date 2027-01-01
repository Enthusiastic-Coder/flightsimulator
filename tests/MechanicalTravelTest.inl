#pragma once
#include "../MechanicalTravel.h"
#include <chrono>
namespace TravelFixture {
using namespace JointLab;

inline Row& add(Batch& b,int method,V n,V r,double d,double v,double projection=1){
    auto& p=b.add();
    p.n=n;p.r=r;p.depth=d*projection;p.v=n*v;
    p.k=20000;p.stroke=.4;p.projection=projection;p.c=100;
    p.onset=.32;p.bump=150000;
    if(method)p.finiteTravel(method);
    return p;
}

inline int run(bool cost){
    int failures=0;
    auto check=[&](const char* key,double value,double tolerance=1e-10){
        if(!cost)std::printf("%s,%.15g,%.15g,%d\n",key,value,tolerance,int(std::abs(value)<=tolerance));
        if(!(std::abs(value)<=tolerance))++failures;
    };
    const auto inv=JointFixture::diagonal(.005,.01,.004);
    const auto heavy=JointFixture::diagonal(.002,.002,.002);
    const V up(0,1,0);
    if(!cost)std::puts("test,residual,tolerance,pass");
    else std::puts("method,rows,medianNs,p95Ns,meanIterations,checksum");
    if(cost){
        for(int method:{0,1,2})for(int count:{1,2,3}){
            std::vector<double> times;
            double sum=0,it=0;
            for(int i=0;i<1001;++i){
                Batch b;
                for(int j=0;j<count;++j){
                    auto& p=add(b,method,up,{j==0?-1.:1.,-1.,j==2?1.:0.},.399,-5-i*.00001);
                    if(j==2){p.k=0;p.mechanical=0;}
                }
                const auto start=std::chrono::steady_clock::now();
                b.solve(100,inv,1./180,{});
                times.push_back(std::chrono::duration<double,std::nano>(std::chrono::steady_clock::now()-start).count());
                sum+=b.dv.y;it+=b.iterations;
            }
            std::sort(times.begin(),times.end());
            std::printf("%d,%d,%.0f,%.0f,%.6g,%.12g\n",method,count,times[500],times[950],it/1001,sum);
        }
        return 0;
    }
    // The original light rotor at -60 m/s exceeds the 20 rad/s increment guard.
    bool guarded=false;
    try {
        Batch set;add(set,2,up,{0,0,1},.4,-60);
        set.solve(100,inv,1./180,{});
    } catch(const std::runtime_error& e){guarded=std::string(e.what())=="4FF increment guard";}
    check("guarded",guarded?0:1);
    for(int method:{1,2}){
        Batch b;auto& p=add(b,method,up,{},.4,0.);
        check("static",p.elastic(.2)-4000);
        check("progressive",p.elastic(.36)-7440);
        check("stroke",p.elastic(.4)-8960);
        check("storage",p.energy(2)-1625.6);
        check("release",p.energy(-.2));
        for(int hz:{150,180,240,360,480,960})for(double vn:{-60.,-1.,-.01,-1.e-12,0.,.1,12.})
        for(double arm:{0.,1.})for(V n:{up,V(.6,.8,0)}){
            const double h=1./hz;
            Batch set;auto& a=add(set,method,n,{0,0,arm},.4,vn,n.y);
            const auto& inertia=vn<-50?heavy:inv;
            set.solve(100,inertia,h,{});
            double speed=(a.v+set.delta(a))*n;
            const auto axis=a.r^n;
            const double K=.01+axis*(inertia*axis);
            const double scale=std::max(1.,a.j);
            check("linear",(set.dv*100.-n*a.j).Magnitude()/scale);
            check("angular",(set.angular-axis*a.j).Magnitude()/scale);
            check("nonadhesion",std::min(0.,a.j));
            check("closing",std::min(0.,speed),1e-8);
            if(a.stopJ>0)check("inelastic",a.j*K+vn,1e-8);
            check("passive",std::max(0.,set.work+a.energy(a.limit()-h*speed)-a.energy(a.limit())),1e-8);
        }
    }
    for(double d:{.2,.36,.4})for(int step=0;step<5;++step){
        Batch b;auto& p=add(b,2,up,{},d,0);
        const double force=p.elastic(d)+(d==.4?3000:0);
        p.v.y=-force/18000;
        b.solve(100,inv,1./180,{});
        check("supported",(p.v+b.dv).y);
        check("stopShare",p.stopJ-(d==.4?3000./180:0.),1e-8);
    }
    for(int count:{2,3})for(bool reverse:{false,true}){
        Batch b;b.reverse=reverse;
        for(int j=0;j<count;++j){
            auto& p=add(b,2,up,{j==0?-1.:1.,-1.,j==2?2.:0.},.4,-5);
            if(j==2){p.k=0;p.mechanical=0;p.v.y=-6;}
        }
        b.solve(100,inv,1./180,{});
        check("coupled",b.error,1e-8);
        check("combinedWork",std::max(0.,b.work));
        if(count==2)check("symmetry",b.dw.Magnitude(),1e-8);
    }
    V moving(0,-2,0);
    for(V normal:{up,V(.6,.8,0),up}){
        Batch b;auto& p=add(b,2,normal,{},.4,0,normal.y);
        p.v=moving;
        b.solve(100,inv,1./180,{});
        moving+=b.dv;
        check("changedNormal",std::min(0.,moving*normal),1e-8);
    }
    // Integrate free drop, loading, passive rebound and separation.
    double depth=-.05,v=-15,peak=0;
    bool bottom=false,released=false;
    for(int i=0;i<240;++i){
        Batch b;auto& p=add(b,2,up,{},depth,v);
        const double before=50*v*v+p.energy(depth);
        b.solve(100,inv,1./240,{});
        v+=b.dv.y;depth-=v/240;
        bottom|=p.stopJ>0;released|=bottom && depth<0 && p.j==0;
        peak=std::max(peak,depth);
        check("drop",std::max(0.,50*v*v+p.energy(depth)-before),1e-8);
    }
    check("travel",peak-.4,1e-8);
    check("separated",released?0:1);
    return failures?1:0;
}
}
