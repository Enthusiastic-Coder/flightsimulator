#include "stdafx.h"
#include "WheelStudy.h"
#include "SpringForceGenerator.h"
#include "WorldSystem.h"
#include "StructuralContact.h"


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
    if(getWorld())
		getWorld()->getHeightFromPosition(pBody->toNonLocalTranslateFrame(spring().separatorPosition(getContactPoint())), spring().getHeightData());

	if (spring().getHeightData().Height() > 10)// turn into configurable setting.
		return;

	const auto surface=pBody->toLocalGroundFrame(spring().getHeightData().Velocity());
    const bool matched=spring().hasWheels() && WheelStudy::mode!=WheelStudy::Reference && WheelStudy::mode!=WheelStudy::DiskOnly;
    const auto velocity=pBody->getTotalBodyVelocity(getContactPoint()) + (matched?-surface:surface);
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
    }

	pBody->setBodyFrame();
	applyForce(pBody, spring().getBodyForce());
}