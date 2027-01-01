#pragma once
#include "ForceMeasurement.h"
#include "PhysicsKernel.h"

// Single frictionless contact against a prescribed support. All vectors
// refer to one common basis, inertia is about the current centre of mass.
namespace StructuralContact {
struct Response {
    bool valid=false;
    double speed=0, inverseRotationalMass=0, mass=0, impulse=0;
};
inline Response evaluate(double m,Matrix3x3D I,Vector3D r,Vector3D n,Vector3D relative,double e,double dt)
{
    if (!(m>0 && dt>0 && e>=0 && e<=1) || !std::isfinite(m) || !std::isfinite(dt)
        || !ForceMeasurement::finiteVector(r) || !ForceMeasurement::finiteVector(relative)
        || !(std::abs(n*n-1)<1e-6) || !(I.e11>0 && I.e11*I.e22>I.e12*I.e21)
        || !(I.det()>0) || !std::isfinite(I.det())
        || std::abs(I.e12-I.e21)+std::abs(I.e13-I.e31)+std::abs(I.e23-I.e32)>1e-6)
        return {};
    const auto arm=r^n;
    double rotational;
    if(PhysicsMath::active()==PhysicsMath::Backend::Legacy)rotational=arm*(I.Inverse()*arm);
    else{
        PhysicsMath::V response;
        const auto axis=PhysicsMath::toGL(arm);
        if(!PhysicsMath::invert(PhysicsMath::toGL(I),true,&response,axis).ok())return {};
        rotational=glm::dot(axis,response);
    }
    const double mass=1./(1./m+rotational);
    const double vn=relative*n;
    const double impulse=mass*(1+e)*std::max(0.,-vn);
    if (!(mass>0 && rotational>=0) || !std::isfinite(vn) || !std::isfinite(mass)
        || !std::isfinite(impulse/dt)) return {};
    return {true,vn,rotational,mass,impulse};
}

// Set only by the isolated calibration entry point, never by live UI.
enum class Study { Off, Reference, Effective, Relaxed, Audit, Combined, Split, Recovery, Joint, Compliant };
inline thread_local Study study=Study::Off;
inline bool laboratory() { return study>=Study::Audit; }
}
