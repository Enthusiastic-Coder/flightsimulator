#include "stdafx.h"
#include "TerrainMeshModel.h"
#include "TerrainGroupObject.h"
#include <algorithm>
#include <iostream>

TerrainMeshModel::TerrainMeshModel()
{
}

void TerrainMeshModel::Build(bool bLand, const TileNode& tileNode, int iLevel)
{
	GPSLocation loc = tileNode.getGPSGroupObject().GetLocation();
	std::string sep("|");
	std::stringstream ss;

	ss << "N" << loc._lat << sep << "E" << loc._lng << sep << (bLand ? "Land" : "Sea");
	setName(ss.str());

    std::cout << "Building Terrain " << ss.str() << std::endl;

	for (size_t chunkNo = 0; chunkNo < tileNode.size(); ++chunkNo)
	{
		std::stringstream ss;
		ss << iLevel << sep << chunkNo;

        TerrainGroupObject* group = (TerrainGroupObject*)addGroup(ss.str());
        group->Build(bLand, tileNode, chunkNo, iLevel);
	}
    calcBoundingBox();
}

MeshGroupObject* TerrainMeshModel::factoryGroupObject(std::string name, std::string parent)
{
    return new TerrainGroupObject(name, parent);
}

void TerrainMeshModel::buildTerrainBuffers()
{
    _chunkBounds.resize(size());
    for (std::size_t i = 0; i < size(); ++i)
    {
        const auto& mesh = (*this)[static_cast<int>(i)]->_meshData;
        if (!mesh.vertexSize())
            continue;
        auto& bounds = _chunkBounds[i];
        bounds.low = bounds.high = mesh.getVertex(0);
        bounds.populated = true;
        for (std::size_t vertex = 1; vertex < mesh.vertexSize(); ++vertex)
        {
            const auto point = mesh.getVertex(vertex);
            bounds.low.x = std::min(bounds.low.x, point.x);
            bounds.low.y = std::min(bounds.low.y, point.y);
            bounds.low.z = std::min(bounds.low.z, point.z);
            bounds.high.x = std::max(bounds.high.x, point.x);
            bounds.high.y = std::max(bounds.high.y, point.y);
            bounds.high.z = std::max(bounds.high.z, point.z);
        }
    }
    BuildVertexBuffers();
}

bool TerrainMeshModel::chunkInFrustum(std::size_t index, const Frustum& frustum) const
{
    if (index >= _chunkBounds.size() || !_chunkBounds[index].populated)
        return true;
    const auto& bounds = _chunkBounds[index];
    for (const auto& plane : frustum.plane)
    {
        const auto& normal = plane.N;
        const Vector3F furthest(normal.x >= 0 ? bounds.high.x : bounds.low.x,
                                normal.y >= 0 ? bounds.high.y : bounds.low.y,
                                normal.z >= 0 ? bounds.high.z : bounds.low.z);
        // Reject only when the entire chunk is outside a plane. Leave a small
        // margin for float arithmetic on the largest GPS terrain tiles.
        if (normal * furthest + plane.D < -2.0f)
            return false;
    }
    return true;
}

