#include "stdafx.h"
#include "WheelStudy.h"
#include "SpringForceGenerator.h"
#include "SuspensionClock.h"
#include "WorldSystem.h"
#include "CoupledImpact.h"
#include "ImpactExperiment.h"
#include "WheelDynamics.h"
#include "StaticSupport.h"
#include "StuntRoad.h"
#include "IntegratedContact.h"
#include "StuntContact.inl"


SpringModel& SpringForceGenerator::spring()
{
	return _spring;
}

void SpringForceGenerator::reset()
{
	GSForceGenerator::reset();
	_spring.reset();
    _last.valid=false;
}

double SpringForceGenerator::Height()
{
	return spring().getHeightData().Height();
}


void SpringForceGenerator::setRecorderHook(FlightRecorder& a)
{
	GSForceGenerator::setRecorderHook(a);
	_spring.setRecorderHook(a);
}

/*if( springTopPt._height < -5 ) //NEED A WAY TO REPORT BACK AIRCRAFT CRASH
{
_pRigidBody->setAngularVelocity(0,0,0);
_pRigidBody->setVelocity(0,0,0);
_pRigidBody->setOrientation(0,0,0);
GPSLocation gpsLoc = _pRigidBody->getGPSLocation();
_pRigidBody->setPosition( GPSLocation(gpsLoc._lat, gpsLoc._lng, gpsLoc._height + 5 ) );
return;
}*/

void SpringForceGenerator::onApplyForce(Particle *p, double dt)
{
	GSRigidBody* pBody = static_cast<GSRigidBody*>(p);
	_last.valid=false;
    if(Proving::lab.car==pBody && Proving::contact(*pBody,spring(),getContactPoint(),dt))return;
    if(SuspensionStudy::probe && getWorld())++SuspensionStudy::probe->queries;
    if(getWorld())
		getWorld()->getHeightFromPosition(pBody->toNonLocalTranslateFrame(spring().separatorPosition(getContactPoint())), spring().getHeightData());

	if (spring().getHeightData().Height() > 10)// turn into configurable setting.
		return;

	const auto surface=pBody->toLocalGroundFrame(spring().getHeightData().Velocity());
    const bool matched=spring().hasWheels() && WheelStudy::mode!=WheelStudy::Reference && WheelStudy::mode!=WheelStudy::DiskOnly;
    const auto velocity=pBody->getTotalBodyVelocity(getContactPoint()) + ((JointLab::active || matched || (StaticSupport::active && spring().hasWheels()))?-surface:surface);
    spring().setVelocityBody(velocity);
	spring().setBodyOrientation(pBody->getGroundOrientation());
	spring().setGravity(pBody->gravity());
	if (spring().hasWheels() || spring().usesAircraftWheelContact())
        spring().update(dt);
    else
    {
        using namespace StructuralContact;
        auto& s=_last;
        s.velocity=velocity;
        s.arm=getContactPoint()-pBody->cg();
        s.pointWorld=pBody->toNonLocalTranslateFrame(getContactPoint());
        s.rotational=pBody->angularVelocity()^s.arm;
        s.normal=QVRotate(~pBody->getGroundOrientation(),
            QVRotate(spring().getHeightData().qNormal().toDouble(),Vector3D(0,1,0)));
        s.gap=Height();
        s.rest=spring().restitution();
        s.separator=spring().separatorDistance();
        double overrideMass=0;
        if (study==Study::Effective || study==Study::Relaxed)
        {
            const auto response=evaluate(pBody->getMass(),pBody->inertiaMatrix(),s.arm,s.normal,velocity,s.rest,dt);
            if (response.valid)
                overrideMass=response.mass*(study==Study::Relaxed ? dt/(dt+.05) : 1.);
        }
        auto* previous=spring().legacyTap();
        if (!previous) spring().setLegacyLoadSample(&s.load);
        spring().update(dt,overrideMass);
        if (previous) s.load=*previous;
        else spring().setLegacyLoadSample(nullptr);
        s.force=spring().getBodyForce();
        s.valid=true;
        // At a bottomed stop keep the compliant normal response. Replace
        // the hard stop and its friction once, after all wheel loads arrive.
        // Frozen normal sweep to full compression, without a separation bias.
        const double clearance=s.gap+s.separator-(spring().unloadedLength()-spring().aircraftStroke());
        const bool swept=ImpactExperiment::coupled() && dt>0 &&
            clearance+dt*std::min(0.,s.normal*velocity)<=0;
        if (auto* set=ImpactLab::active; set && spring().isGroundContact() && (s.load.bodyStop>0 || swept)) {
            if(auto* batch=JointLab::active){
                batch->strike=true;
                auto& p=batch->add();p.r=s.arm;p.n=s.normal;p.v=velocity;
                p.force=&s.force;p.stop=&s.load.bodyStop;
                p.mu=std::abs(spring().groundFrictionCoefficient());p.basis({0,0,-1});
                p.depth=std::max(0.,spring().unloadedLength()-spring().aircraftStroke()-s.separator-s.gap);
                if(ImpactExperiment::coupled()){
                    p.target=-std::max(0.,clearance)/dt;
                    p.deck=surface;p.stopStiffness=spring().aircraftSpringStiffness();
                }
                if(study==Study::Compliant){
                    p.k=4*spring().aircraftSpringStiffness();
                    p.c=std::sqrt(p.k*pBody->getMass());
                }
                // Keep the authored compliant part. Only the excess stop is replaced.
                s.force=s.normal*std::max(0.,s.force*s.normal-s.load.bodyStop);
                pBody->setBodyFrame();applyForce(pBody,s.force);
                return;
            }
            auto& c=set->append();
            c.r=s.arm;
            c.n=s.normal;
            c.free=velocity;
            c.mu=std::abs(spring().groundFrictionCoefficient());
            c.target=s.rest*std::max(0.,-s.load.rate);
            if (study==Study::Recovery)
                c.target+=ImpactLab::bias(spring().unloadedLength()-spring().aircraftStroke()-s.separator-s.gap,dt);
            c.force=&s.force;
            c.stop=&s.load.bodyStop;
            s.force=s.normal*std::max(0.,s.force*s.normal-s.load.bodyStop);
            pBody->setBodyFrame();
            applyForce(pBody,s.force);
            return;
        }
    }

	pBody->setBodyFrame();
	applyForce(pBody, spring().getBodyForce());
    if (auto* lab=StaticSupport::active; lab && spring().hasWheels()) {
        auto& w=lab->append();
        auto& s=spring();
        w.spring=&s;
        const auto normal=QVRotate(~pBody->getGroundOrientation(),
            QVRotate(s.getHeightData().qNormal().toDouble(),Vector3D(0,1,0)));
        WheelStudy::Basis basis(normal,QVRotate(MathSupport<double>::MakeQHeading(s.getSteeringAngle()),Vector3D(0,0,-1)));
        const auto patch=s.separatorPosition(getContactPoint());
        w.arm=patch-pBody->cg();w.surface=surface;
        w.free=pBody->getTotalBodyVelocity(patch)-surface;
        w.t=basis.t;w.s=basis.s;
        w.normal=basis.valid?std::max(0.,s.getBodyForce()*basis.n):0.;
        w.mu=std::abs(s.groundFrictionCoefficient());
        w.radius=s.getWheelRadius();w.inertia=2;
        w.omega=-s.getWheelSpeed()/w.radius;
        const double share=.5*(getContactPoint().z<0?lab->bias:1-lab->bias);
        w.brake=lab->demand*share*pBody->getMass()*9.80665*.25*w.radius;
    }
    if (auto* lab=WheelDynamics::active; lab && spring().hasWheels()) {
        auto& w=lab->append();
        w.spring=&spring();
        const auto normal=QVRotate(~pBody->getGroundOrientation(),
            QVRotate(spring().getHeightData().qNormal().toDouble(),Vector3D(0,1,0)));
        WheelStudy::Basis basis(normal,QVRotate(MathSupport<double>::MakeQHeading(spring().getSteeringAngle()),Vector3D(0,0,-1)));
        const auto patch=spring().separatorPosition(getContactPoint());
        w.arm=patch-pBody->cg();
        w.velocity=pBody->getTotalBodyVelocity(patch)-surface;
        w.t=basis.t;w.s=basis.s;
        w.normal=basis.valid?std::max(0.,spring().getBodyForce()*basis.n):0.;
        w.mu=std::abs(spring().groundFrictionCoefficient());
        w.radius=spring().getWheelRadius();
        w.inertia=lab->scale*2.0;
        w.omega=-spring().getWheelSpeed()/w.radius;
        const double share=getContactPoint().z<0?.29:.21;
        w.brake=lab->demand*share*pBody->getMass()*9.80665*.25*w.radius;
        w.drive=.25*pBody->getMass()*lab->acceleration*w.radius;
    }
}