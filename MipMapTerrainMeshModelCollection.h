#pragma once

#include "stdafx.h"
#include "Paths.h"
#include "MipMapTerrainMeshModel.h"
#include <memory>

class Renderer;

class MipMapTerrainMeshModelCollection : public ISceneryEnvironment
{
public:
    bool load(const std::string& tile, int terrainDimensions, int mipmapLevel);
    void swap(MipMapTerrainMeshModelCollection& other) { _collection.swap(other._collection); }
    void clear() { _collection.clear(); }
    void BuildVertexBuffers();
	size_t size() const;
	MipMapTerrainMeshModel* operator[](size_t idx );

    void Render(Renderer *args, bool bLand, bool bReflection, unsigned int shadowMapCount, const GPSLocation& cameraPos);
    void RenderChildren(Renderer *r, unsigned int shadowMapCount, const GPSLocation& cameraPos);
	bool getHeightFromPosition( const GPSLocation& gpsLocation, HeightData& heightData ) const override;

private:
    std::vector<std::unique_ptr<MipMapTerrainMeshModel>> _collection;
};



