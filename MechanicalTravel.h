#pragma once
#include "IntegratedContact.h"
#include "ImpactExperiment.h"

// Dedicated single-trajectory calibration process. No retained impulse across leaves.
namespace TravelLab {
using namespace JointLab;
inline bool nearStop(const Row& p,double dt){
    return p.spring && p.stroke>0 &&
        p.depth-dt*std::min(0.,p.v*p.n)>=.8*p.limit();
}
inline void prepare(Batch& b,int method,double dt=0){
    b.paired=true;
    for(int i=0;i<b.count;++i){
        auto& p=b.rows[i];
        if(p.spring && method>0)p.finiteTravel(method);
        if(method>=3){
            const double ratio=method==3?4.:16.;
            if(p.spring)p.backing=ratio*p.k;
            else{
                if(!(p.stopStiffness>0))throw std::domain_error("missing structural stiffness");
                p.compliantHull=true;
                p.k=ratio*p.stopStiffness;
                // Swept positive gap consumes the approach before loading.
                p.depth+=p.target*dt;
            }
        }
    }
}
inline void trace(const Batch& set,double dt,double m,Matrix3x3D inv,int variant,int event){
    for(int i=0;i<set.count;++i){
        const auto& p=set.rows[i];
        const auto axis=p.r^p.n;
        const double vn=p.v*p.n,after=(p.v+set.delta(p))*p.n;
        const double start=p.mechanical && !p.backing?std::min(p.limit(),p.depth):p.depth;
        const double end=start-dt*after;
        const auto angular=(p.r^p.impulse())+p.reaction();
        std::fprintf(stderr,"TR,%llu,%d,%d,%d,%d",PhysicsMath::counts.steps,event,variant,i,int(p.spring!=nullptr));
        for(double value:{ImpactExperiment::parentTime,dt,p.r.x,p.r.y,p.r.z,p.n.x,p.n.y,p.n.z,
            p.depth,p.projection,p.stroke,p.k,p.c,vn,after,p.j,p.stopJ,p.x,p.y,p.initial,p.spin,p.inertia,
            1/(1/m+axis*(inv*axis)),angular.x,angular.y,angular.z,p.energy(start),p.energy(end),
            .5*p.stopJ*(vn+after),p.c*after*after*dt*(p.j>p.stopJ),set.work,set.heat,set.sliding,
            set.support,set.error,double(set.iterations),p.target,p.b,p.brake,p.radius,
            p.v.x,p.v.y,p.v.z,p.impulse().x,p.impulse().y,p.impulse().z})
            std::fprintf(stderr,",%.15g",value);
        if(variant>=3){
            const double change=p.stored(end)-p.stored(start);
            const double heat=-(p.j-dt*p.reactionN(end))*after;
            for(double value:{p.backing,p.extension(end),p.stored(start),p.stored(end),
                p.reactionN(end),heat,p.j*.5*(vn+after)+change+heat,
                p.impulse()*p.deck,std::hypot(p.x,p.y)-p.mu*p.j})
                std::fprintf(stderr,",%.17g",value);
        }
        std::fputc('\n',stderr);
    }
}
// Simulate alternatives from a common free state. Never write through spring pointers.
inline void compare(const Batch& source,double mass,Matrix3x3D inv,double h,V freeW,int event){
    for(int method=0;method<=(ImpactExperiment::compareCompliance?4:2);++method)
    for(int hz:{0,180,240,360,480,960}){
        auto b=source;
        const double dt=hz?1./hz:h;
        for(int i=0;i<b.count;++i){
            b.rows[i].brake*=dt/h;
            b.rows[i].target*=h/dt;
        }
        prepare(b,method,dt);
        b.solve(mass,inv,dt,freeW);
        trace(b,dt,mass,inv,method,event+(hz?10:0));
    }
}
}
