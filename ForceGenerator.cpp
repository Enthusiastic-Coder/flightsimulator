#include "StdAfx.h"
#include "ForceGenerator.h"
#include "PhysicsKernel.h"
#include "ImpactExperiment.h"

ForceGenerator::ForceGenerator() 
: _bIsActive(true) 
{
}

void ForceGenerator::onBeforeUpdate( Particle *p, double dt)
{
	_appliedForce = Vector3D();
}

void ForceGenerator::onAfterUpdate(Particle* p, double dt)
{
}

void ForceGenerator::applyForce(Particle* particle, const Vector3D& force )
{
	double MAX_FORCE = 8e8;
	
	Vector3D & f = (*const_cast<Vector3D*>(&force));
			
    if(PhysicsMath::monitor){
        auto& c=PhysicsMath::counts;
        ++c.forces;c.forceMax=std::max(c.forceMax,f.Magnitude());
    }
	if(ImpactExperiment::unrestricted()){
        if(!std::isfinite(f.Magnitude()))throw std::domain_error("nonfinite generator");
    }else if( fabs(f.x) > MAX_FORCE || fabs(f.y) > MAX_FORCE || fabs(f.z) > MAX_FORCE)
    {
        if(PhysicsMath::monitor){
            ++PhysicsMath::counts.forceHits;
            PhysicsMath::counts.event('F',f,f.Unit()*MAX_FORCE,0,particle->getMass());
        }
        f = f.Unit() * MAX_FORCE;
    }

	if( particle->isParticle() )
		particle->applyForce( getContactPoint(), f );
	else
	{
		RigidBody *pRigidBody = static_cast<RigidBody*>(particle);
        auto arm=studyThroughCG ? Vector3D{} : getContactPointCG(pRigidBody->cg());
        // Attachments are authored in body axes. Match the applied force's
        // frame before the rigid body forms the cross product.
        if (!pRigidBody->isLocalFrame() && arm*arm>0)
            arm=pRigidBody->toNonLocalFrame(arm);
        pRigidBody->applyForce(arm,f);

		if( !pRigidBody->isLocalFrame() )
			f = pRigidBody->toLocalFrame(force);
	}

	_appliedForce += f;

	//if( fabs(_appliedForce.x) > MAX_FORCE || fabs(_appliedForce.y) > MAX_FORCE || fabs(_appliedForce.z) > MAX_FORCE)
		//_appliedForce = _appliedForce.Unit() * MAX_FORCE;
}

void ForceGenerator::setContactPoint(const Vector3D &contactPoint ) 
{ 
	_contactPoint = contactPoint; 
}

const Vector3D& ForceGenerator::getContactPoint() const
{ 
	return _contactPoint; 
}

Vector3D ForceGenerator::getContactPointCG(const Vector3D& cg) const
{ 
	return _contactPoint-cg; 
}

const Vector3D& ForceGenerator::getAppliedForce()  const
{ 
	return _appliedForce; 
}

bool ForceGenerator::isActive(Particle* p) const
{ 
	return _bIsActive; 
}
	
void ForceGenerator::setIsActive(bool bIsActive)	
{ 
	_bIsActive = bIsActive; 
}

void ForceGenerator::reset()
{
	_appliedForce.Reset();
}
