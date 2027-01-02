#pragma once
#include "../IntegratedContact.h"
namespace CorrectionFixture {
using namespace JointLab;
inline int check(){
    Row p;
    p.k=42000;p.c=2100;p.stroke=.25;p.projection=.96;
    p.finiteTravel(3);p.backing=4*p.k;
    int count=0,errors=0;
    for(double x:{-.02,0.,.1,p.onset,p.limit(),.26,.4}){
        for(double y:{-.01,0.,.11,p.onset,p.limit(),.284,.45}){
            const double f=p.averageForce(x,y);
            const double balance=f*(y-x)-p.stored(y)+p.stored(x);
            ++count;
            if(!(std::abs(balance)<1e-9 && f>=0 && p.averageForce(x,x)==p.reactionN(x)))++errors;
        }
        p.depth=x;
        for(double h:{1./180,1./240,1./480,1./960})
        for(double u:{-8.,-.1,0.,1.,15.}){
            const double j=p.solveMid(u,.002,h),v=u+.001*j;
            const double heat=(h*p.averageForce(x,x-h*v)-j)*v;
            ++count;
            if(!(j>=0 && heat>=-1e-8 && std::abs(p.midpointJ(v,h)-j)<1e-8))++errors;
        }
    }
    p.depth=0;
    if(!p.outside(.4,.05)||p.outside(.26,.05)||!p.outside(NAN,.05))++errors;
    std::printf("work and release %d errors %d\n",count,errors);
    return errors?1:0;
}
inline int coupling(){
    int count=0;
    for(double budget:{0.,.01,2.,10.})
    for(double grip:{0.,.1,1.,5.})
    for(double u:{-4.,0.,.5,2.}){
        TangentBlock a{1.3,.13,.75,.45,-.03,1.,u,.7,-.8,budget,grip};
        auto s=a.solve();
        double x=a.xx*s.x+a.xy*s.y+a.xb*s.b+a.u;
        double y=a.xy*s.x+a.yy*s.y+a.yb*s.b+a.v;
        double g=a.xb*s.x+a.yb*s.y+a.bb*s.b+a.g;
        double px=s.x-x,py=s.y-y;
        const double f=std::min(1.,grip/std::max(1e-30,std::hypot(px,py)));
        if(!(std::hypot(px*f-s.x,py*f-s.y)<1e-9 &&
             std::abs(s.b-std::clamp(s.b-g,-budget,budget))<1e-9))return 1;
        ++count;
    }
    for(bool reverse:{false,true}){
        Batch b;b.block=true;b.reverse=reverse;
        for(int i=0;i<4;++i){
            auto& p=b.add();p.n={0,1,0};p.basis({0,0,-1});p.mu=.4;
            p.radius=.35;p.inertia=2;p.brake=10;p.v={0,-.1,0};
        }
        b.solve(100,JointFixture::diagonal(.01,.01,.01),1./180,{});
        if(!(std::abs(b.dv.y-.1)<1e-12 && b.iterations<128 && b.angular.Magnitude()<1e-10))return 2;
    }
    std::printf("disk and brake optimality %d + two redundant orders\n",count);
    return 0;
}
}
