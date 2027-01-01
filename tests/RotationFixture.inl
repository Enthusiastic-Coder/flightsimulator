#pragma once
#include "../RotationLab.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <chrono>

#include "RotationMath.inl"

namespace RotationStudy {
inline void fields(std::ostream& out,V v){out<<','<<v.x<<','<<v.y<<','<<v.z;}
inline int batch(const char* path,bool costs,bool compare=false){
    std::ifstream file(path);
    if(!file)return 1;
    std::string line;
    auto& out=std::cout;
    out<<std::setprecision(17);
    if(compare)out<<"case,method,hz,steps,libraryAngleRad,libraryRate,customH,glmH,customEnergy,glmEnergy,glmMaxRelH,glmMaxRelE,qw,qx,qy,qz\n";
    else if(costs)out<<"case,method,hz,batch,ns,iterations,checksum\n";
    else out<<"case,method,hz,index,t,dt,wx,wy,wz,qw,qx,qy,qz,Hx,Hy,Hz,E,Lx,Ly,Lz,work,rawNorm,norm,det,orth,x,y,z,vx,vy,vz,ax,ay,az,gx,gy,gz,Tx,Ty,Tz,maxH,rmsH,maxE,rmsE,maxNorm,maxP,limits,failures,iterations\n";
    while(std::getline(file,line)){
        std::replace(line.begin(),line.end(),',',' ');
        Setup s;
        double x,y,z,a,b,c;
        std::istringstream r(line);
        auto vec=[&](V& v){r>>v.x>>v.y>>v.z;};
        r>>s.id>>s.law>>s.mode>>s.hz>>s.steps>>s.stride>>s.jitter>>s.rounded>>s.mass;
        vec(s.cg);r>>x>>y>>z>>a>>b>>c;vec(s.w);r>>s.q.n;vec(s.q.v);
        vec(s.torque);vec(s.force);vec(s.arm);vec(s.v);
        if(!r || s.mass<=0 || s.hz<=0 || s.stride<=0 || s.steps<=0 || s.mode<0 || s.mode>7)return 2;
        s.I=M(x,a,b,a,y,c,b,c,z);
        if(compare){Comparison::parallel(s);continue;}
        Laboratory l;l.reset(s);
        auto& body=l.b;
        if(costs){
            Scope scoped(s.mode);
            for(int j=0;j<400;++j){
                l.reset(s);
                using Clock=std::chrono::steady_clock;
                auto start=Clock::now();
                for(int i=0;i<200;++i)body.update(1./s.hz);
                const auto ns=std::chrono::duration<double,std::nano>(Clock::now()-start).count()/200;
                out<<s.id<<','<<s.mode<<','<<s.hz<<','<<j<<','<<ns<<','<<l.iterations<<','<<energy(body)<<'\n';
            }
            continue;
        }
        double mh=0,me=0,mq=0,mp=0,sh=0,se=0;
        for(int i=0;i<=s.steps;++i){
            if(i)l.tick();
            auto q=body.getOrientation();
            auto h=momentum(body);
            double E=energy(body),det=0,orth=basis(q,det);
            double dh=(h-l.H0-l.L).Magnitude()/std::max(1.,l.H0.Magnitude());
            double de=std::abs(E-l.E0-l.work)/std::max(1.,l.E0);
            if(!std::isfinite(dh+de+orth)){std::cerr<<s.id<<" nonfinite "<<i<<'\n';break;}
            mh=std::max(mh,dh);me=std::max(me,de);sh+=dh*dh;se+=de*de;
            mq=std::max(mq,std::abs(q.Magnitude()-1));
            mp=std::max(mp,(body.velocity()*s.mass-l.P0-l.P).Magnitude());
            if(i%s.stride && i!=s.steps)continue;
            out<<s.id<<','<<s.mode<<','<<s.hz<<','<<i<<','<<l.t<<','<<l.dt;
            fields(out,body.angularVelocity());out<<','<<q.n;fields(out,q.v);fields(out,h);
            out<<','<<E;fields(out,l.L);
            out<<','<<l.work<<','<<l.info.rawNorm<<','<<q.Magnitude()<<','<<det<<','<<orth;
            for(auto v:{body.position(),body.velocity(),l.alpha,l.gyro,l.torqueW})fields(out,v);
            out<<','<<mh<<','<<std::sqrt(sh/(i+1))<<','<<me<<','<<std::sqrt(se/(i+1))
               <<','<<mq<<','<<mp<<','<<l.limits<<','<<l.failures<<','<<l.iterations<<'\n';
        }
    }
    return out?0:3;
}
inline int checks(){
    auto check=[](bool condition,int line){if(!condition)std::cerr<<"rotation failure line "<<line<<'\n';return condition;};
#define ROT_CHECK(expr) if(!check((expr),__LINE__))return __LINE__
    const V u{.3,-.7,1.1};
    const M tensor(3,.2,.1,.2,4,-.3,.1,-.3,6);
    for(V a:{V{},V{1.5707963267948966,0,0},V{0,1.5707963267948966,0},V{0,0,1.5707963267948966},V{3.141592653589793,0,0},V{.3,-1,2}}){
        auto q=rotation(a);double det;
        ROT_CHECK(basis(q,det)<1e-12 && std::abs(det-1)<1e-12);
        ROT_CHECK(distance(q,q*(-1.))<1e-12);
        auto world=QVRotate(q,u);
        ROT_CHECK((QVRotate(~q,world)-u).Magnitude()<1e-12);
        auto H=QVRotate(q,tensor*u);
        ROT_CHECK(std::abs(H*world-u*(tensor*u))<1e-12);
        ROT_CHECK((QVRotate(q,tensor.Inverse()*QVRotate(~q,H))-world).Magnitude()<1e-12);
        ROT_CHECK(distance(q*rotation(u),rotation(world)*q)<1e-12);
    }
    Laboratory l;
    auto run=[&](Setup s){l.reset(s);for(int i=0;i<s.steps;++i)l.tick();};
    Setup s;
    run(s);
    ROT_CHECK(std::abs(energy(l.b)-l.E0-.06059123337)<1e-9);
    for(int mode:{3,4,5,6}){
        s=Setup{};s.mode=mode;run(s);
        ROT_CHECK((momentum(l.b)-l.H0).Magnitude()/l.H0.Magnitude()<1e-5);
        ROT_CHECK(std::abs(energy(l.b)-l.E0)<1e-5 && !l.failures);
        s.I=tensor;run(s);ROT_CHECK(std::abs(energy(l.b)-l.E0)<1e-5);
        s=Setup{};s.mode=mode;s.w={};s.law="gravity";s.force={0,-98.0665,0};run(s);
        ROT_CHECK(l.b.angularVelocity().Magnitude()==0 && std::abs(l.b.velocity().y+98.0665)<1e-9);
        s.force={};s.torque={.3,0,0};run(s);
        ROT_CHECK(std::abs(l.b.angularVelocity().x-1)<1e-9 && std::abs(energy(l.b)-l.work)<1e-9);
        s.torque={};s.law="pair";s.arm={1,0,0};s.force={0,3,0};s.steps=1;run(s);
        ROT_CHECK(std::abs(l.b.angularVelocity().z-1)<1e-10 && l.b.velocity().Magnitude()==0);
        s.law="impact";run(s);ROT_CHECK(std::abs(l.b.velocity().y-.3)<1e-12);
        s=Setup{};s.mode=mode;s.I=M(5,0,0,0,5,0,0,0,5);run(s);
        ROT_CHECK(distance(l.b.getOrientation(),rotation(s.w*10.))<.0002);
        s.I=M(4,0,0,0,4,0,0,0,6);s.w={.1,0,1};run(s);
        ROT_CHECK(std::abs(l.b.angularVelocity().y-.1*std::sin(5.))<1e-5);
        s=Setup{};s.mode=mode;s.w={.001,3,-.0005};s.steps=1800;l.reset(s);
        double low=3;
        for(int i=0;i<s.steps;++i){l.tick();low=std::min(low,l.b.angularVelocity().y);}
        ROT_CHECK(low< -2.9);
    }
    s=Setup{};s.mode=4;run(s);
    auto reversed=s;reversed.w=-l.b.angularVelocity();reversed.q=l.b.getOrientation();
    run(reversed);ROT_CHECK(distance(l.b.getOrientation(),s.q)<1e-9 && (l.b.angularVelocity()+s.w).Magnitude()<1e-9);
    s.law="world";s.torque={.05,-.02,.06};s.mode=5;run(s);
    ROT_CHECK((momentum(l.b)-l.H0-s.torque*10.).Magnitude()<1e-9);
    s=Setup{};s.mode=4;s.I=M(5,0,0,0,5,0,0,0,5);s.w={0,0,6.283185307179586};
    run(s);auto phase=distance(l.b.getOrientation(),s.q);
    s.hz*=2;s.steps*=2;run(s);ROT_CHECK(distance(l.b.getOrientation(),s.q)<phase*.26);
    s=Setup{};run(s);ROT_CHECK(method==0 && sample==nullptr && std::abs(energy(l.b)-l.E0-.06059123337)<1e-9);
#undef ROT_CHECK
    return 0;
}
}
