#pragma once
#include "../ContactPlatform.h"
namespace ContactLab {
inline int validation(bool cost){
    int errors=0;
    const M R=glm::mat3_cast(increment({.23,-.8,1.7}));
    const M I=R*M(2,.1,.3,.1,900,.4,.3,.4,899)*glm::transpose(R);
    const V p(2,3,1),n=glm::normalize(V(.4,1,.7));
    if(!cost)std::puts("case,rate,index,j,vn,after,dp,dh,deltaE,support,loss,error,iterations");
    for(double e:{0.,.3,1.})for(double speed:{-40.,-1.,.1}){
        Body a{5,{1,3,2},speed*n,{.02,0,0},I},b{9,{2,2,2},{},{},M(7.)};
        auto h=a.H()+b.H(),mom=a.mass*a.v+b.mass*b.v;
        double energy=a.energy()+b.energy(),vn=glm::dot(a.velocity(p)-b.velocity(p),n);
        double j=collide(a,b,p,n,e),after=glm::dot(a.velocity(p)-b.velocity(p),n);
        double de=a.energy()+b.energy()-energy,loss=-.5*j*(1-e)*vn;
        double dp=glm::length(a.mass*a.v+b.mass*b.v-mom),dh=glm::length(a.H()+b.H()-h);
        if(!(j>=0 && std::abs(after-(vn<0?-e*vn:vn))<1e-8 && std::abs(de+loss)<1e-8 &&
             dp<1e-10*std::max(1.,j) && dh<1e-10*std::max(1.,j)))++errors;
        if(!cost)std::printf("pair,%.2f,0,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,0,%.15g,%.15g,1\n",e,j,vn,after,dp,dh,de,loss,de+loss);
    }
    // Four corners and two redundant rows on a frozen body, common deck sample.
    if(cost)std::puts("method,rows,medianNs,p95Ns,meanIterations,checksum");
    for(int k=cost?-1:0;k<(cost?4:14);++k){
        std::vector<double> times;
        double sum=0,passes=0;
        const int count=k<2?1:k==2?4:6;
        for(int i=0;i<(cost?501:3);++i){
            Platform deck;
            deck.seconds=.5;deck.feature=1;
            if(k==1 || k==2 || k==9 || k==12 || k==13)deck.v.x=6;
            if(k==5 || k==9)deck.omega.y=.3;
            if(k==6 || k==9)deck.omega.x=.1;
            if(k==7)deck.omega.z=-.2;
            if(k==8 || k==9)deck.v.y=1;
            deck.q=increment(deck.omega*deck.seconds);
            const auto normal=deck.normal();
            const double m=8000,h=1./180;
            const auto centre=deck.q*V(k==10?14.:2.,1,0);
            V freeV=deck.velocity(centre)-normal*(9.80665*h);
            if(k==1 || k==13)freeV.x-=6;
            if(k==3 || k==4)freeV.x-=(k==3?1.:5.)*h;
            if(k==11)freeV+=normal*2.;
            if(k==12)freeV-=normal*3.;
            auto start=std::chrono::steady_clock::now();
            JointLab::Batch set;
            double vn=0,after=0,j=0;
            for(int z=0;z<count;++z){
                int id=i==0?z:i==1?count-1-z:(z+1)%count;
                auto r=deck.q*V(count==1?0.:id%2?1.:-1.,-1.,count==1?0.:(id/2)%2?2.:-2.);
                auto point=centre+r;
                if(!deck.covers(point))continue;
                auto& row=set.add();
                row.r=sdk(r);row.n=sdk(normal);row.deck=sdk(deck.velocity(point));
                row.v=sdk(freeV+glm::cross(deck.omega,r))-row.deck;
                row.mu=.267949;row.basis(sdk(deck.q*V(0,0,-1)));
                vn=row.n*row.v;
            }
            const auto inv=JointFixture::diagonal(.00005,.00004,.00008);
            if(cost && k==-1){
                auto& row=set.rows[0];
                auto result=StructuralContact::evaluate(m,JointFixture::diagonal(20000,25000,12500),row.r,row.n,row.v,0,h);
                sum+=result.impulse;
            }else set.solve(m,inv,h,sdk(deck.omega));
            auto end=std::chrono::steady_clock::now();
            times.push_back(std::chrono::duration<double,std::nano>(end-start).count());
            passes+=set.iterations;
            for(int z=0;z<set.count;++z){
                auto& row=set.rows[z];j+=row.j;
                after=std::max(after,std::abs(row.n*(row.v+set.delta(row))));
                if(!(row.j>=0 && std::hypot(row.x,row.y)<=row.mu*row.j+1e-9))++errors;
            }
            sum+=j;
            if(cost)continue;
            V dv=toGL(set.dv),dw=toGL(set.dw);
            double de=m*glm::dot(dv,freeV+.5*dv)+glm::dot(toGL(set.angular),deck.omega+.5*dw);
            V linear(0.),angular(0.);
            for(int z=0;z<set.count;++z){
                auto& row=set.rows[z];
                linear+=toGL(row.impulse());
                angular+=glm::cross(toGL(row.r),toGL(row.impulse()));
            }
            double dp=glm::length(m*dv-linear);
            double dh=glm::length(dw*V(20000,25000,12500)-angular);
            if(dp>1e-10*std::max(1.,j) || dh>1e-10*std::max(1.,j))++errors;
            double error=de-set.support-set.work;
            if(!(std::abs(error)<1e-7 && set.work<1e-7 && (k!=10 && k!=11 ? j>0 : j==0)))++errors;
            if(k==3 && std::abs(dv.x-h)>1e-8)++errors;
            if(k==4 && dv.x>=5*h)++errors;
            std::printf("deck%d,180,%d,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%d\n",
                k,i,j,vn,after,dp,dh,de,set.support,-set.work,error,set.iterations);
        }
        if(cost){
            std::sort(times.begin(),times.end());
            std::printf("%d,%d,%.0f,%.0f,%.3f,%.12g\n",k,count,times[250],times[475],passes/501,sum);
        }
    }
    return errors?1:0;
}
}
