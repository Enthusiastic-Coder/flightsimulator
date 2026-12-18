#pragma once

#include <SerializableStdStream.h>
#include "HeightTerrainData.h"
#include "TerrainMeshModel.h"
#include "MeshModel.h"
#include "TextureLoader.h"
#include <jibbs/matrix/MatrixArrayCoords.h>

class Renderer;

class MipMapTerrainMeshModel :
    public std::vector<TerrainMeshModel*>,
	public ISceneryEnvironment,
	public ISerializable
{
public:

	SERIALIZE_WRITE_BEGIN(1, 0)
		TextureLoader::writeTexture(*pIStream, _groundTextureFile);
        SERIALIZE_WRITE_ENTRY(_chunkDims)
		SERIALIZE_WRITE_OBJECT(_scaledHeightData)
		SERIALIZE_WRITE_ENTRY(_chunkCount)
		SERIALIZE_WRITE_ENTRY(_iMaxLevel)
		SERIALIZE_WRITE_THIS_PTR_VECTOR()
		SERIALIZE_WRITE_END()

		SERIALIZE_READ_BEGIN(1, 0)
		_groundTextureFile = TextureLoader::readTexture(*pIStream, _groundTexture);
        SERIALIZE_READ_ENTRY(_chunkDims)
		SERIALIZE_READ_OBJECT(_scaledHeightData)
		SERIALIZE_READ_ENTRY(_chunkCount)
		SERIALIZE_READ_ENTRY(_iMaxLevel)
        SERIALIZE_READ_THIS_RAW_VECTOR()
		_scaledHeightData.Build();
	SERIALIZE_READ_END()

	MipMapTerrainMeshModel();
    ~MipMapTerrainMeshModel();
    MipMapTerrainMeshModel(const MipMapTerrainMeshModel&) = delete;
    MipMapTerrainMeshModel& operator=(const MipMapTerrainMeshModel&) = delete;

	bool Load(std::string strTitleName, int terrainDimensions);
	void Build(int terrainDimensions, int mipmapLevel);
	void BuildVertexBuffers();

    void Render(Renderer *r, bool bLand, const GPSLocation& cameraPos);
    void RenderChildren(Renderer* r, unsigned int shadowMapCount) const;
    void setGroundDetail(const std::string& filename, const GPSLocation& uvOrigin,
                         const GPSLocation& uEdge, const GPSLocation& vEdge);
	GPSLocation GetLocation() const;
    bool hasGroundTexture() const { return _groundTexture.isCreated(); }
	bool getHeightFromPosition(const GPSLocation& gpsLocation, HeightData& heightData) const override;
    float surfaceElevation(const GPSLocation& location) const;

	void attachModel(MeshModel & model, GPSLocation location, float fDisplacement = 0.0f);

private:
    void clearMeshes();
	QOpenGLTexture _groundTexture{QOpenGLTexture::Target2D};
    TextureLoader::TextureFile _groundTextureFile;
    QOpenGLTexture _groundDetail{QOpenGLTexture::Target2D};
    Vector2F _groundDetailOrigin;
    Vector2F _groundDetailU;
    Vector2F _groundDetailV;
	ScaledHeightTerrainData _scaledHeightData;
	MatrixArrayCoords _chunkDims;
	size_t _chunkCount;
	int _iMaxLevel;

	struct ChildMeshModel
	{
		ChildMeshModel(GPSLocation l, MeshModel* m)
			:location(l), meshModel(m)
		{}
		GPSLocation location;
		MeshModel* meshModel;
	};

	std::vector<ChildMeshModel> _childrenModels;
};
