#include "stdafx.h"
#include "WheelSpringForceGenerator.h"
#include "SuspensionClock.h"
#include "SpringModel.h"
#include "GSRigidBody.h"
#include "WorldSystem.h"
#include "StaticSupport.h"
#include "IntegratedContact.h"
#include "ImpactExperiment.h"
#include "AudiPresentation.h"


WheelSpringForceGenerator::WheelSpringForceGenerator()
{
	spring().setHasWheels(true);
}

void WheelSpringForceGenerator::onBeforeUpdate(Particle* p, double dt)
{
    SpringForceGenerator::onBeforeUpdate(p, dt);
    if (spring().usesAircraftWheelContact() && !isActive(p))
        spring().clearAircraftContact();
}

void WheelSpringForceGenerator::onApplyForce(Particle *p, double dt)
{
	GSRigidBody* pBody = static_cast<GSRigidBody*>(p);
    auto& wheel = spring();
    if (wheel.usesAircraftWheelContact())
    {
        if (!getWorld() || dt <= 0)
            return;
        if(SuspensionStudy::probe)++SuspensionStudy::probe->queries;
        auto& surface = wheel.getHeightData();
        const auto unloaded = wheel.aircraftUnloadedPoint(getContactPoint());
        if (!getWorld()->getHeightFromPosition(pBody->toNonLocalTranslateFrame(unloaded), surface))
        {
            wheel.clearAircraftContact();
            return;
        }
        const auto normal = QVRotate(~pBody->getGroundOrientation(),
            QVRotate(surface.qNormal().toDouble(), Vector3D(0, 1, 0)));
        const double clearance = surface.Height() + AircraftWheel::legacyHeightBias;
        const auto patch = wheel.aircraftPatch(getContactPoint(), clearance, normal);
        const auto velocity = pBody->getTotalBodyVelocity(patch) -
                              pBody->toLocalGroundFrame(surface.Velocity());
        const double oldRim=JointLab::active?-wheel.getWheelSpeed():0.;
        const auto force = wheel.updateAircraftContact(dt, clearance, normal, velocity);
        if(auto* lab=StaticSupport::active) {
            auto& p=lab->points[lab->count-1];
            p.arm=patch-pBody->cg();
            p.surface=pBody->toLocalGroundFrame(surface.Velocity());
        }
        pBody->setBodyFrame();
        pBody->applyForce(patch - pBody->cg(), force);
        const double projection=-(wheel.suspensionAxis()*normal);
        const bool eligible=ImpactExperiment::bottom>0 && projection>.2 && clearance<0;
        if(auto* batch=JointLab::active; batch && (wheel.aircraftContact().normal>0 || eligible)){
            auto& p=batch->add();
            const auto& params=wheel.aircraftWheelParameters();
            p.previous=force;p.force=&_appliedForce;
            p.spring=&wheel;p.n=normal;p.v=velocity;p.r=patch-pBody->cg();
            p.depth=-clearance;p.k=wheel.aircraftSpringStiffness();
            if(ImpactExperiment::bottom>=0){
                p.stroke=wheel.aircraftStroke();p.projection=projection;
                p.deck=pBody->toLocalGroundFrame(surface.Velocity());
            }
            p.c=wheel.aircraftDamping()*std::min(1.,p.depth/.012);
            p.onset=.8*wheel.aircraftStroke();p.bump=3*p.k/wheel.aircraftStroke();
            p.basis(QVRotate(MathSupport<double>::MakeQHeading(wheel.getSteeringAngle()),Vector3D(0,0,-1)));
            p.inertia=params.inertia;p.radius=wheel.getWheelRadius();
            p.spin=oldRim/p.radius;p.mu=wheel.aircraftContact().surfaceFriction;
            p.brake=dt*wheel.aircraftContact().brakeRequest*params.brakeForcePerDesignLoad*9.80665*wheel.channelMass()*p.radius;
        }
        _appliedForce = force;
        return;
    }
	QuarternionD qSteering = MathSupport<double>::MakeQHeading(spring().getLocalSteeringDirection() - pBody->getEuler().y);
	spring().setSteeringOrientation(qSteering);
	SpringForceGenerator::onApplyForce(p, dt);
}

////////////////////////////

WheelSpringForceGenerator::WheelSpringPivotObject::WheelSpringPivotObject(SpringModel& spring, bool bIsSuspensionOnly, bool bNoRotation) :
	SpringPivotObject(spring),
	_bIsSuspensionOnly(bIsSuspensionOnly),
	_bNoRotation(bNoRotation)
{ }

void WheelSpringForceGenerator::WheelSpringPivotObject::applyTransform(unsigned int camID)
{
	if (_bIsSuspensionOnly)
		SpringPivotObject::applyTransform(camID);
	else
	{
		Matrix4x4D& mv = OpenGLPipeline::Get(camID).GetModel().Top();
		mv.Translate(getT());
        const auto shown=AudiPresentation::display(_spring);
        mv.Translate(0, _spring.getWheelRadius() - shown.travel, 0);

		bool hasR = !(getR() == Vector3F::Null());

		if (hasR)
		{
			mv.Translate(-getT());
			mv.Translate(getR());
		}

        mv.RotateModel(0, shown.steer, 0);

		if (hasR)
		{
			mv.Translate(-getR());
			mv.Translate(getT());
		}

		if (!_bNoRotation)
            mv.RotateModel(-shown.spin, 0, 0);

		mv.Translate(0, -_spring.getWheelRadius(), 0);
		mv.Translate(-getT());
	}
}
