#pragma once
#include "RotationStudy.h"
#include <algorithm>
#include <string>

namespace RotationStudy {
struct Setup {
    std::string id="Top",law="free";
    int mode=0,hz=150,steps=1500,stride=1,jitter=0,rounded=0;
    double mass=10;
    V cg{},w{.7,1.3,-.55},v{},torque{},force{},arm{};
    M I{3,0,0,0,4,0,0,0,6};
    Q q{1,0,0,0};
};
inline V momentum(const RigidBody& b){
    return QVRotate(b.getOrientation(),b.inertiaMatrix()*b.angularVelocity());
}
inline double energy(const RigidBody& b){
    auto w=b.angularVelocity();
    return .5*(w*(b.inertiaMatrix()*w));
}
struct Laboratory {
    Setup cfg;
    RigidBody b;
    V H0{},P0{},L{},P{},alpha{},gyro{},torqueW{};
    double E0=0,work=0,t=0,dt=0;
    Step info;
    int index=0,limits=0,iterations=0,failures=0;
    void reset(const Setup& s){
        cfg=s;
        b.setBodyFrame();b.reset();
        b.setMass(s.mass);b.setCG(s.cg);b.setInertiaMatrix(s.I);
        b.setOrientation(s.q);b.setAngularVelocity(s.w);
        b.setPosition(0,0,0);b.setVelocity(s.v);
        H0=momentum(b);E0=energy(b);P0=s.v*s.mass;
        L=P=alpha=gyro=torqueW=V{};
        work=t=dt=0;info={};index=limits=iterations=failures=0;
    }
    void tick(){
        dt=(cfg.jitter?(index%2?1.35:.65):1.)/cfg.hz;
        const auto& law=cfg.law;
        auto q=b.getOrientation();
        V w=b.angularVelocity();
        gyro=w^(cfg.I*w);
        V T=cfg.torque;
        if(law=="world")T=QVRotate(~q,T);
        if(law=="sine")T*=std::sin(2*t);
        if(law=="pulse" && index>=cfg.hz/4)T={};
        if(law=="step" && index<cfg.hz)T={};
        if(law=="reverse" && index>=cfg.steps/2)T*= -1.;
        if(law=="alternate" && index%2)T*= -1.;
        if(law=="kick")T=index==0?T/dt:V{};
        b.setTorque(T);b.setForce({});
        V f=cfg.force;
        if(law=="gravity" || law=="worldForce")f=QVRotate(~q,f);
        if(law=="impact" || law=="pair" || law=="repeat")
            f=(index==0 || (law=="repeat" && index%cfg.hz==0))?f/dt:V{};
        b.applyForce(cfg.arm,f);
        if(law=="couple" || law=="pair")b.applyForce(-cfg.arm,-f);
        info={};
        Scope select(cfg.mode,&info);
        b.update(dt);
        if(cfg.rounded){
            auto a=b.getOrientation();auto u=b.angularVelocity();
            b.setAngularVelocity(float(u.x),float(u.y),float(u.z));
            b.setOrientation(Q(float(a.n),float(a.v.x),float(a.v.y),float(a.v.z)));
        }
        torqueW=QVRotate(q,b.getTorque());
        L+=torqueW*dt;P+=QVRotate(q,b.getForce())*dt;
        work+=.5*dt*(b.getTorque()*(w+b.angularVelocity()));
        alpha=(b.angularVelocity()-w)/dt;
        limits+=info.torqueLimit || info.rateLimit;
        failures+=info.failed;
        iterations+=info.iterations;
        ++index;t+=dt;
    }
};
inline double distance(Q a,Q b){
    const auto d=(~a)*b;
    return 2*std::atan2(d.v.Magnitude(),std::abs(d.n));
}
inline double basis(Q q,double& det){
    auto x=QVRotate(q,V{1,0,0}),y=QVRotate(q,V{0,1,0}),z=QVRotate(q,V{0,0,1});
    det=x*(y^z);
    return std::max({std::abs(x*y),std::abs(y*z),std::abs(z*x),
                     std::abs(x*x-1),std::abs(y*y-1),std::abs(z*z-1)});
}
}
