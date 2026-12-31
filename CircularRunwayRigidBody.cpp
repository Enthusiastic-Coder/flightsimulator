#include "HeightData.h"
#include "stdafx.h"
#include "CircularRunwayRigidBody.h"
#include "MeshModel.h"
#include "ProceduralMeshModels.h"
#include "CircularSurface.h"


CircularRunwayRigidBody::CircularRunwayRigidBody(std::string name) :
	JSONRigidBody(name, JSONRigidBody::Type::PLANE)
{
}


CircularRunwayRigidBody::~CircularRunwayRigidBody()
{
}

bool CircularRunwayRigidBody::getHeightFromPosition(const GPSLocation & position, HeightData & heightData) const
{
	const CircularRunwayMeshModel* mesh = (const CircularRunwayMeshModel*)getMeshModel();

	if (mesh == nullptr)
		return false;

    const auto origin=getGPSLocation();
    const auto q=origin.makeQOrientation();
    const auto p=QVRotate(~q,position.position()-origin.position());
    if (std::abs(p.x)>1900 || std::abs(p.z)>1900 || std::hypot(p.x,p.z)<1400)
        return false;
    CircularSurface::Hit hit;
    if (!CircularSurface::query(mesh->getBoundary(),p,hit)) return false;
    const auto n=QVRotate(~position.makeQOrientation(),QVRotate(q,hit.normal));
    heightData.setData(float(hit.gap),CircularSurface::contactFrame(n));
    return true;
}
