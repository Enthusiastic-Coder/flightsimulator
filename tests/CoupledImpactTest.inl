#pragma once
#include "CoupledImpact.h"
#include "StepImpulseAudit.h"
#include <cstdio>
#include <chrono>

inline int testCoupledImpact(bool timings)
{
    using namespace ImpactLab;
    int failures=0;
    std::puts("case,index,error,tolerance,pass");
    auto check=[&](const char* name,int i,double error,double tolerance=1e-9) {
        const bool pass=std::abs(error)<=tolerance;
        failures+=!pass;
        std::printf("%s,%d,%.17g,%.17g,%d\n",name,i,error,tolerance,int(pass));
    };
    check("off",0,active || StructuralContact::study!=StructuralContact::Study::Off);
    const Matrix3x3D I(4,.2,1,.2,5,.3,1,.3,3);
    const Matrix3x3D R(.8,-.36,.48,.6,.48,-.64,0,.8,.6);
    const Vector3D up(0,1,0),zero(0,0,0);
    int id=0;
    for (auto r:{zero,Vector3D(2,0,0),Vector3D(-2,0,0),Vector3D(0,0,2),Vector3D(0,0,-2)})
    for (auto n:{up,Vector3D(.6,.8,0)})
    for (double speed:{-20.,-2.,-1e-8,0.,1.})
    for (double e:{0.,.4,1.}) {
        const Vector3D w(.1,.2,.3),surface(1,2,3);
        const auto v=n*speed+Vector3D(0,0,3)+surface-(w^r);
        auto one=StructuralContact::evaluate(2,I,r,n,v+(w^r)-surface,e,.01);
        auto rotated=StructuralContact::evaluate(2,R*I*R.Transpose(),R*r,R*n,R*(v+(w^r)-surface),e,.01);
        Set s;
        auto& c=s.append();
        c.r=r;c.n=n;c.free=v+(w^r)-surface;c.target=e*std::max(0.,-speed);
        s.solve(2,I.Inverse());
        check("rotation",id,one.impulse-rotated.impulse);
        check("positiveMass",id,!one.valid || !(one.mass>0) || c.lambda<0);
        check("restitution",id,(c.free+s.delta(c))*n-(speed<0?-e*speed:speed));
        check("linear",id,(s.dv*2.-n*one.impulse).Magnitude());
        check("angular",id,(I*s.dw-(r^(n*one.impulse))).Magnitude());
        auto E=[&](Vector3D a,Vector3D b){return a*a+.5*(b*(I*b));};
        const double dE=E(v+s.dv,w+s.dw)-E(v,w)-surface*c.impulse();
        check("movingWork",id,dE-s.work);
        check("passive",id++,dE+(speed<0?.5*one.mass*(1-e*e)*speed*speed:0.));
    }
    for (int order=0;order<3;++order) {
        Set s;
        for (int j=0;j<4;++j) {
            auto& c=s.append();
            c.r={double((j+order)%2?1:-1),0,0};
            c.free={0,-3,0}; c.n=up;
        }
        s.solve(2,I.Inverse());
        check("redundantOrder",order,(s.dv-up*3.).Magnitude()+s.dw.Magnitude(),1e-6);
        check("complementarity",order,s.residual,1e-6);
    }
    Set slide;
    auto& c=slide.append();
    c.n=up;c.free={3,-2,4};c.mu=.3;
    slide.solve(2,I.Inverse());
    check("disk",0,c.tangent.Magnitude()-.3*c.lambda);
    check("opposes",0,std::max(0.,c.tangent*c.free));
    check("correctionBound",0,bias(1,.01)-.25);
    check("noOverlap",0,bias(-1,.01));
    check("rotatingDeck",0,StructuralContact::evaluate(2,I,zero,up,Vector3D(0,2,0)-(Vector3D(0,0,1)^Vector3D(2,0,0)),0,.01).impulse);
    StepImpulseAudit audit;
    audit.expected=27;
    int seen=0;
    audit.observe=[&](const auto&,auto,auto){++seen;};
    StepImpulseAudit::Branch b;
    b.dt=.001;
    for (int i=0;i<27;++i) { ++audit.branches;audit.emitBranch(b,zero,{}); }
    check("allLeaves",seen,!audit.complete() || seen!=27);
    ++audit.branches;
    check("missingDetected",0,audit.complete() || audit.dropped()!=1);
    // A prescribed wheel impulse is part of the free motion, never
    // another rigid constraint. Emit fixtures for independent active sets.
    for (int layout=0;layout<8;++layout) for (int order=0;order<3;++order) {
        Set s;
        const int count=layout<2?2:4;
        for (int i=0;i<count;++i) {
            int k=order==0?i:order==1?count-1-i:(i+1)%count;
            auto& p=s.append();
            p.r={k%2?1.:-1.,-.5,k/2?1.:-1.};
            if (layout==3 && k==3) p.r=Vector3D(1,-.5,-1);
            if (layout==4 && k==3) p.r={1.00001,-.5,-1};
            p.n=layout==5 ? Vector3D(.6,.8,0) : up;
        }
        for (int i=0;i<count;++i) {
            auto& p=s.points[i];
            Vector3D omega(0,0,layout==1?.8:0);
            if (layout==6) omega=I.Inverse()*(Vector3D(-.7,0,0)^up);
            p.free=up*(layout==7?.5:layout==6?-2.5:-3.)+(omega^p.r);
        }
        s.solve(2,I.Inverse());
        if (timings) for (int i=0;i<count;++i) {
            const auto& p=s.points[i];
            std::printf("matrix,%d,%d,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.17g,%d,%.12g,%.12g\n",
                layout,order,i,p.r.x,p.r.y,p.r.z,p.n.x,p.n.y,p.n.z,p.free*p.n,p.lambda,s.iterations,s.residual,s.work);
        }
    }
    if (timings) {
        using Clock=std::chrono::steady_clock;
        volatile double sum=0;
        for (int count:{1,2,4}) for (int k=0;k<101;++k) {
            auto start=Clock::now();
            int iterations=0;
            for (int j=0;j<100;++j) {
                Set s;
                for(int i=0;i<count;++i) {
                    auto& p=s.append();
                    p.r={double(i%2?1:-1),0,double(i/2?1:-1)};
                    p.free={1,-2-j*.001,0};p.n=up;p.mu=.36;
                }
                s.solve(2,I.Inverse());
                sum+=s.work;
                iterations=s.iterations;
            }
            std::printf("ns%d,%d,%.2f,%d,1\n",count,k,std::chrono::duration<double,std::nano>(Clock::now()-start).count()/100,iterations);
        }
    }
    return failures?1:0;
}
