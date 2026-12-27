#pragma once

#include "MeshModel.h"
#include "TileNode.h"

class TerrainMeshModel : public MeshModel
{
public:
	TerrainMeshModel();
	void Build(bool bLand, const TileNode& tileNode, int iLevel);
    void buildTerrainBuffers();
    bool chunkInFrustum(std::size_t index, const Frustum& frustum) const;

protected:
    MeshGroupObject* factoryGroupObject(std::string name, std::string parent) override;

private:
    struct ChunkBounds
    {
        Vector3F low;
        Vector3F high;
        bool populated = false;
    };
    std::vector<ChunkBounds> _chunkBounds;
};
