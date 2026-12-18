
#pragma once

#include "JSONRigidBodyBuilder.h"
#include "ObjMeshRigidBody.h"

class HeathrowTowerRigidBody : public ObjMeshRigidBody
{
public:
	HeathrowTowerRigidBody()
		: ObjMeshRigidBody("HeathrowTower", QStringLiteral("heathrowtower.obj"),
            {{1.06929147f, 6.14747763f, 0.124069735f},
             {6142784.5f, -43.5956612f, -83.2897644f,
              -43.5956612f, 5852890.0f, -706.161377f,
              -83.2897644f, -706.161377f, 6145105.0f},
             {{-42.3550987f, -9.5214901f, -33.5332985f}, {31.8008995f, 80.957901f, 33.5332985f}}})
	{
		setMass(100);
		Matrix3x3D m;
		m.LoadIdentity();
		setInertiaMatrix(m);
		setCG(Vector3D());
		setEuler(0, 0, 0);
		setPosition(GPSLocation(51.471866, -0.465477,2.0));
	}

    void update(double dt) override
	{
		// Empty Implementation as this is static body.

	}
};

class StaticAirplane : public JSONRigidBody
{
public:
	StaticAirplane(std::string name, GPSLocation loc)
		: JSONRigidBody(name)
	{
		setMass(100);
		Matrix3x3D m;
		m.LoadIdentity();
		setInertiaMatrix(m);
		setCG(Vector3D());

		setEuler(0, -90, 0);
		setPosition(loc);
	}

    void update(double dt) override
	{
		// Empty Implementation as this is static body.
	}

};
