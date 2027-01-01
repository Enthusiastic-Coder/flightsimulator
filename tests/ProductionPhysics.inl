#pragma once
#include "../PhysicsKernel.h"
#include "../RotationLab.h"
#include "MathPolicy.inl"
#include <chrono>

namespace ProductionPhysics {
inline int check(){
    using namespace PhysicsMath;
    int errors=0;
    auto verify=[&](bool pass,const char* name){
        if(!pass){++errors;std::fprintf(stderr,"Failed %s\n",name);}
    };
    const int id=selected;
    std::printf("K%d M%d R%d\n",id,int(active()),RotationStudy::method);
    verify(int(active())==std::min(2,id) && RotationStudy::method==(id>=3?id:0),"dispatch");
    RigidBody b;
    const V centre(.3,-.2,.1);
    const M scaledTensor=M(.001)*M(3,0,0,0,4,0,0,0,6);
    if(id){
        verify(!b.setInertiaMatrix(sdk(M(0.))) && !b.hasInertia(),"cold reject");
        b.update(.01);
    }
    verify(b.setMassProperties(10,sdk(centre),sdk(scaledTensor)),"valid");
    const M old=toGL(b.inverseInertia());
    const M historical=toGL(historicalSDKInverse(sdk(scaledTensor)));
    verify(norm(scaledTensor*historical-M(7.2e-8))<1e-20,"historical adjugate");
    if(id || CheckedSDK<Matrix3x3D>::value)
        verify(norm(scaledTensor*old-M(1.))<1e-12,"scaledTensor inverse");
    else
        verify(norm(old-historical)<1e-20,"pinned SDK rollback");
    if(id){
        for(M bad:{M(0.),M(-1.),M(1,0,0,0,1,0,0,0,3),M(1,0,0,.1,1,0,0,0,1),
                   M(std::numeric_limits<double>::infinity()),M(std::numeric_limits<double>::quiet_NaN())}){
            verify(!b.setMassProperties(20,{},sdk(bad)),"reject");
            verify(b.getMass()==10 && norm(toGL(b.cg())-centre)==0 &&
                norm(toGL(b.inertiaMatrix())-scaledTensor)==0 && norm(toGL(b.inverseInertia())-old)==0,"transaction");
        }
        verify(!b.setMassProperties(-2,{},sdk(scaledTensor)),"mass");
    }
    const M I(3,.2,0,.2,4,.1,0,.1,6);
    verify(b.setInertiaMatrix(sdk(I)) && norm(toGL(b.inverseInertia())*I-M(1.))<1e-12,"refresh");
    const Q q=glm::angleAxis(1.3,glm::normalize(V(1,2,3)))*glm::angleAxis(-.3,V(0,0,1));
    V r(1,2,1),f(-2,.4,3);
    b.setOrientation(sdk(q));b.setBodyFrame();b.applyForce(sdk(r),sdk(f));
    verify(norm(q*toGL(b.getTorque())-glm::cross(q*r,q*f))<1e-12,"off centre");
    b.update(1e-5);
    verify(norm(toGL(b.velocity())*10.-q*f*1e-5)<1e-12,"linear impulse");
    verify(norm(toGL(RotationStudy::momentum(b))-q*glm::cross(r,f)*1e-5)<1e-12,"angular impulse");
    b.reset();
    verify(b.angularVelocity().Magnitude()==0 && b.getTorque().Magnitude()==0,"reset");
    {
        Override isolated(1);
        RotationStudy::Scope method(4);
        verify(active()==Backend::Corrected && !productionKernel(),"lab isolation");
    }
    verify(selected==id && int(active())==std::min(2,id) && RotationStudy::method==(id>=3?id:0),"restore");
    RotationStudy::Setup s;
    b.setOrientation(s.q);b.setAngularVelocity(s.w);b.setInertiaMatrix(s.I);
    auto H=RotationStudy::momentum(b);
    for(int i=0;i<1500;++i)b.update(1./150);
    double dh=(RotationStudy::momentum(b)-H).Magnitude()/H.Magnitude();
    double de=RotationStudy::energy(b)-5.0225;
    std::printf("relativeH %.17g dE %.17g\n",dh,de);
    verify(std::abs(b.getOrientation().Magnitude()-1)<1e-12,"normalisation");
    if(id<3)verify(std::abs(de-.06059123337)<1e-9,"historical drift");
    else verify(dh<1e-7 && std::abs(de)<(id==5?1e-5:5e-7),"free conservation");
    return errors?1:0;
}
inline int cost(){
    using namespace PhysicsMath;
    std::puts("profile,operation,pass,ns,checksum");
    for(int op=0;op<6;++op)for(int pass=-1;pass<31;++pass){
        RigidBody b;
        b.setMassProperties(10,{},Matrix3x3D(3,.2,0,.2,4,.1,0,.1,6));
        b.setOrientation({1,0,0,0});b.setAngularVelocity(.7,1.3,-.55);
        const auto q=sdk(glm::angleAxis(.001,V(0,1,0)));
        Vector3D v(.2,1.,-.5);
        const auto I=b.inertiaMatrix();
        const auto start=std::chrono::steady_clock::now();
        for(int i=0;i<4096;++i){
            switch(op){
            case 0:b.update(1./180);break;
            case 1:v=active()==Backend::GLM?sdk(rotateFrame(toGL(q),toGL(v))):QVRotate(q,v);break;
            case 2:b.applyForce(v,{1,.1,.2});break;
            case 3:v=active()==Backend::GLM?sdk(toGL(v)+glm::cross(toGL(v),toGL(I)*toGL(v))*1e-6):v+(v^(I*v))*1e-6;break;
            case 4:v=sdk(toGL(v)+V(1e-7));break;
            case 5:v=active()==Backend::GLM?sdk(toGL(I)*toGL(v)*.15):I*v*.15;break;
            }
        }
        const auto ns=std::chrono::duration<double,std::nano>(std::chrono::steady_clock::now()-start).count();
        if(pass>=0)std::printf("%d,%d,%d,%.7g,%.15g\n",selected,op,pass,ns/4096,v.x+b.angularVelocity().y+b.getTorque().z);
    }
    return 0;
}
}
