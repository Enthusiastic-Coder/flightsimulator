#pragma once
#include "CircularSurface.h"
#include "JSONRigidBody.h"
#include "WheelSpringForceGenerator.h"

namespace CircularSurface {
struct Reading {
    Vector3D p,radial,velocity;
    double r,speed,accel;
    explicit Reading(const JSONRigidBody& body) {
        p=local(body.getGPSLocation());
        r=radius(p);
        radial=p-centre(); radial.y=0;
        radial=radial/std::max(.001,r);
        auto q=~origin().makeQOrientation();
        velocity=QVRotate(q,body.velocity());
        speed=std::hypot(velocity.x,velocity.z);
        accel=-(radial*QVRotate(q,body.forceSample().acceleration));
    }
};
struct Wheel {
    Vector3D n,forward,side,f;
    double load,capacity,grip,longitudinal,lateral,vx,vz,spin,compression;
    Wheel(JSONRigidBody& b,SpringModel& s) {
        n=QVRotate(~b.getGroundOrientation(),QVRotate(s.getHeightData().qNormal().toDouble(),Vector3D(0,1,0))).Unit();
        auto dir=QVRotate(MathSupport<double>::MakeQHeading(s.getSteeringAngle()),Vector3D(0,0,-1));
        auto tangent=dir-n*(n*dir);
        if(tangent.Magnitude()<1e-8) tangent=Vector3D(1,0,0)^n;
        forward=tangent.Unit();
        side=forward^n;
        f=s.getBodyForce();
        load=f*n;
        longitudinal=f*forward;
        lateral=f*side;
        capacity=s.getMaxFrictionForce();
        grip=capacity>0 ? std::hypot(longitudinal,lateral)/capacity : -1;
        vx=s.getVelocityBody()*side;
        vz=s.getVelocityBody()*forward;
        spin=-s.getWheelSpeed();
        compression=s.usesAircraftWheelContact()?s.aircraftContact().compression:s.unloadedLength()-s.separatorDistance();
    }
};
}
