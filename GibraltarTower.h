#pragma once
#include "ObjMeshRigidBody.h"
#include "GibraltarLayout.h"

class GibraltarTowerRigidBody : public ObjMeshRigidBody
{
public:
    GibraltarTowerRigidBody()
        : ObjMeshRigidBody("GibraltarTower", QStringLiteral("generaltower.obj"),
            {{0.f, 0.f, 0.f},
             {1.f,0.f,0.f,0.f,1.f,0.f,0.f,0.f,1.f},
             {{-3.105f,0.f,-3.124f},{3.105f,32.001f,3.124f}}})
    {
        setMass(100);
        setCG(Vector3D());
        setEuler(0,0,0);
        setPosition(GPSLocation(GibraltarLayout::towerLat, GibraltarLayout::towerLon, 0));
    }
    void update(double) override {} // static scenery, no dedicated collision mesh
};
