#pragma once
#include "PhysicsKernel.h"

namespace ContactLab {
using namespace PhysicsMath;
// One immutable world-space support sample, externally prescribed.
struct Platform {
    double seconds=0;
    int feature=0;
    V centre{},v{},omega{},halfSize{10,0,10};
    Q q{1,0,0,0};
    V velocity(V p)const{return v+glm::cross(omega,p-centre);}
    V normal()const{return q*V(0,1,0);}
    bool covers(V p)const{
        const auto d=glm::conjugate(q)*(p-centre);
        return std::abs(d.x)<=halfSize.x && std::abs(d.z)<=halfSize.z;
    }
};
struct Body {
    double mass;
    V x,v,w;
    M inertia;
    V velocity(V p)const{return v+glm::cross(w,p-x);}
    V H()const{return inertia*w+glm::cross(x,mass*v);}
    double energy()const{return .5*(mass*glm::dot(v,v)+glm::dot(w,inertia*w));}
    double inverseMass(V p,V n)const{
        const V a=glm::cross(p-x,n);
        return 1/mass+glm::dot(a,glm::inverse(inertia)*a);
    }
    void kick(V p,V j){
        v+=j/mass;
        w=glm::inverse(inertia)*(inertia*w+glm::cross(p-x,j));
    }
};
inline double collide(Body& a,Body& b,V p,V n,double e){
    if(!(std::abs(glm::dot(n,n)-1)<1e-12 && e>=0 && e<=1 &&
        a.mass>0 && b.mass>0 && invert(a.inertia).ok() && invert(b.inertia).ok()))
        throw std::domain_error("invalid collision");
    const double vn=glm::dot(a.velocity(p)-b.velocity(p),n);
    if(!std::isfinite(vn))throw std::domain_error("invalid velocity");
    const double j=std::max(0.,-(1+e)*vn/(a.inverseMass(p,n)+b.inverseMass(p,n)));
    a.kick(p,j*n);b.kick(p,-j*n);
    return j;
}
}
