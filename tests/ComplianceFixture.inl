#pragma once
#include "../IntegratedContact.h"
namespace ComplianceFixture {
using namespace JointLab;
using JointFixture::diagonal;
inline int check(){
    // Underdamped single mass. At first zero total force the road releases.
    std::puts("hz,zeta,t,reference,rebound,peakN,peakDepth,heat,residual");
    for(double z:{0.,.15,.5})for(int hz:{120,150,180,240,360,480,960,7680}){
        const double h=1./hz,m=400,k=40000,w=std::sqrt(k/m);
        const double exact=2*std::acos(z)/(w*std::sqrt(1-z*z));
        double v=-2,d=0,peak=0,depth=0,heat=0,residual=0;
        for(int i=0;i<=hz;++i){
            Batch b;
            auto& p=b.add();
            p.n={0,1,0};p.v=p.n*v;p.k=k;p.c=2*z*m*w;p.depth=d;p.compliantHull=true;
            b.solve(m,diagonal(1,1,1),h,{});
            if(!p.j){
                double t=i*h;
                std::printf("%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                    hz,z,t,exact,v,peak,depth,heat,residual);
                if(std::abs(t-exact)>2*h || v<=0 || v>2.00000001 || heat<0 || residual>1e-8)return 1;
                break;
            }
            double u=v+b.dv.y,end=d-h*u;
            double q=p.c*u*u*h;
            residual+=.5*m*(u*u-v*v)+p.stored(end)-p.stored(d)+q;
            if(i==hz || p.j<0 || std::abs(b.work-.5*m*(u*u-v*v))>1e-8)return 2;
            peak=std::max(peak,p.j/h);depth=std::max(depth,end);
            heat+=q;v=u;d=end;
        }
    }
    return 0;
}
inline int path(){
    std::puts("ratio,hz,order,deck,impulse,angular,work,support,iterations,error");
    for(double ratio:{4.,16.})for(int hz:{120,150,180,240,360,480,960}){
        const double h=1./hz;
        V first{},spin{};
        for(int order:{0,1,2})for(double deck:{0.,3.}){
            Batch b;
            V n(0,1,0);
            for(int i=0;i<3;++i){
                auto& p=b.add();
                int index=order==1?2-i:order==2?(i+1)%3:i;
                p.r={index-1.,-1.,.25};p.n=n;p.deck=n*deck;
                p.v=n*(deck-3.-index)-p.deck;
                p.k=40000;p.c=2000;p.stroke=.1;p.depth=.12;
                p.finiteTravel(3);p.backing=p.k*ratio;
                for(double x:{.04,.09,.12}){
                    double derivative=(p.stored(x+1e-7)-p.stored(x-1e-7))/2e-7;
                    if(std::abs(derivative-p.reactionN(x))>1e-4 || p.energy(.5)!=p.energy(.1))return 1;
                }
            }
            b.solve(400,diagonal(.01,.01,.01),h,{});
            V j{},a{};
            for(int i=0;i<3;++i){
                const auto& p=b.rows[i];
                j+=p.impulse();a+=p.r^p.impulse();
            }
            if(!order && !deck){first=j;spin=a;}
            if((j-first).Magnitude()>1e-6 || (a-spin).Magnitude()>1e-6 ||
               (b.dv*400.-j).Magnitude()>1e-9 || (b.dw*100.-a).Magnitude()>1e-9 ||
               std::abs(b.support-deck*j.y)>1e-9 || b.error>1e-7 || b.iterations==128)return 2;
            std::printf("%.0f,%d,%d,%.0f,%.17g,%.17g,%.17g,%.17g,%d,%.17g\n",
                ratio,hz,order,deck,j.y,a.z,b.work,b.support,b.iterations,b.error);
        }
    }
    return 0;
}
}
