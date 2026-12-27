#include "stdafx.h"

#include <jibbs/gps/GPSModelTransform.h>

#include "MipMapTerrainMeshModel.h"
#include "TileNode.h"
#include "GPSTerrainData.h"
#include "GibraltarLayout.h"
#include "MeshModel.h"
#include "TerrainMeshModel.h"
#include "SRTM30HeightTerrainData.h"
#include "OpenGLRenderer.h"
#include "FramePerformance.h"
#include <QOpenGLShaderProgram>
#include "OpenGLPipeline.h"
#include "Paths.h"

#define CHUNK_DIMENSIONS		(16)


MipMapTerrainMeshModel::MipMapTerrainMeshModel() :
	_chunkCount(0), _iMaxLevel(0) {}

MipMapTerrainMeshModel::~MipMapTerrainMeshModel()
{
    clearMeshes();
}

void MipMapTerrainMeshModel::clearMeshes()
{
    for (auto* mesh : *this)
        delete mesh;
    clear();
}

void MipMapTerrainMeshModel::BuildVertexBuffers()
{
    for (TerrainMeshModel* model: *this)
        model->buildTerrainBuffers();

    for (const ChildMeshModel& it : _childrenModels)
		it.meshModel->BuildVertexBuffers();
}

bool MipMapTerrainMeshModel::Load(std::string strTitleName, int terrainDimensions)
{
    const bool gradeGibraltarRunway = strTitleName == GibraltarLayout::runwayTerrainTile;
	SRTM30HeightTerrainData srtm30heightData;

    _groundTextureFile = {OUTPUT_IMAGE_ROOT_FOLDER + strTitleName + ".png",
                          QOpenGLTexture::LinearMipMapLinear, QOpenGLTexture::ClampToEdge};
    if (!TextureLoader::loadTexture(_groundTexture, _groundTextureFile.filename,
                                    _groundTextureFile.minification, QOpenGLTexture::Linear,
                                    _groundTextureFile.wrap))
        return false;

	std::transform(strTitleName.begin(), strTitleName.end(), strTitleName.begin(), ::toupper);

	if (!srtm30heightData.Load(OUTPUT_SRTM3_ROOT_FOLDER + strTitleName + ".hgt"))
		return false;

	_scaledHeightData.Load(srtm30heightData, terrainDimensions);
    if (gradeGibraltarRunway)
    {
        using namespace GibraltarLayout;
        const GPSLocation origin(eastLat, eastLon);
        const auto rotation = MathSupport<float>::MakeQHeading(heading);
        const auto corner = [&](float lateral, float along) {
            return origin + QVRotate(rotation, Vector3F(lateral, 0, -along));
        };
        const float halfWidth = width / 2;
        _scaledHeightData.gradeFootprint({corner(-halfWidth, 0), corner(halfWidth, 0),
                                         corner(halfWidth, length), corner(-halfWidth, length)},
                                        runwayElevationMetres);
    }
	return true;
}

void MipMapTerrainMeshModel::Build(int terrainDimensions, int mipmapLevel)
{
	_scaledHeightData.Build();

    GPSTerrainData meshObject(_scaledHeightData);
	meshObject.Build(terrainDimensions);

	TileNode tileNode(meshObject);
	tileNode.Build(CHUNK_DIMENSIONS, mipmapLevel);

	_chunkCount = tileNode.size();
	_iMaxLevel = tileNode.maxLevel();
	_chunkDims.setDims(tileNode.chunkDim());

	clearMeshes();

	//Land
	for (int i = 0; i <= _iMaxLevel; ++i)
	{
        push_back(new TerrainMeshModel);
		back()->Build(true, tileNode, i);
	}

	//Sea
    push_back(new TerrainMeshModel);
	back()->Build(false, tileNode, 0);
}

void MipMapTerrainMeshModel::setGroundDetail(const std::string& filename, const GPSLocation& uvOrigin,
                                            const GPSLocation& uEdge, const GPSLocation& vEdge)
{
    const GPSLocation tileUV = uvOrigin - GetLocation();
    const GPSLocation uAxis = uEdge - uvOrigin;
    const GPSLocation vAxis = vEdge - uvOrigin;
    const double determinant = uAxis._lng * vAxis._lat - uAxis._lat * vAxis._lng;
    if (std::abs(determinant) < 1.0e-10)
        return;

    // Terrain UVs are longitude and latitude offsets within the one-degree tile.
    _groundDetailOrigin = Vector2F(tileUV._lng, tileUV._lat);
    _groundDetailU = Vector2F(vAxis._lat / determinant, -vAxis._lng / determinant);
    _groundDetailV = Vector2F(-uAxis._lat / determinant, uAxis._lng / determinant);
    TextureLoader::loadTexture(_groundDetail, filename, QOpenGLTexture::LinearMipMapLinear,
                               QOpenGLTexture::Linear, QOpenGLTexture::ClampToEdge);
}

void MipMapTerrainMeshModel::Render(Renderer* r, bool bLand, const GPSLocation& cameraPos)
{
    constexpr int groundDetailUnit = 1;
    auto& shader = r->progId();
    const auto location = GetLocation();
    const bool gibraltarLand = bLand && location._lng == -6.0 &&
        (location._lat == 36.0 || location._lat == 35.0);
    const bool enhancedLand = gibraltarLand && shader.uniformLocation("gibraltarLandEnabled") >= 0;
    if (enhancedLand)
    {
        shader.setUniformValue("gibraltarLandEnabled", 1);
        shader.setUniformValue("gibraltarLandTexel",
            1.0f / std::max(1, _groundTexture.width()),
            1.0f / std::max(1, _groundTexture.height()));
    }

    const bool renderGroundDetail = bLand && _groundDetail.isCreated() &&
        shader.uniformLocation("groundDetailEnabled") >= 0;
    if (renderGroundDetail)
    {
        glFunctions().glActiveTexture(GL_TEXTURE0 + groundDetailUnit);
        _groundDetail.bind();
        glFunctions().glActiveTexture(GL_TEXTURE0);
        shader.setUniformValue("groundDetailEnabled", 1);
        shader.setUniformValue("groundDetailTexture", groundDetailUnit);
        shader.setUniformValue("groundDetailOrigin", _groundDetailOrigin.x, _groundDetailOrigin.z);
        shader.setUniformValue("groundDetailU", _groundDetailU.x, _groundDetailU.z);
        shader.setUniformValue("groundDetailV", _groundDetailV.x, _groundDetailV.z);
    }

    if (bLand)
        _groundTexture.bind();

	GPSLocation diffGPS = cameraPos - GetLocation();
	Vector2I centralIDX(diffGPS._lng * _chunkDims.getX(), (1 - diffGPS._lat) * _chunkDims.getY());

    OpenGLPipeline& mat = OpenGLPipeline::Get(r->camID);

    for (size_t i = 0; i < _chunkCount; ++i)
	{
		int level(_iMaxLevel + 1);

		if (bLand)
		{
			Vector2I diffIDX = Vector2I(_chunkDims.toMatrixPos(i)) - centralIDX;
            level = std::max(abs(diffIDX.x), abs(diffIDX.z));
            // Keep the highest existing mesh LOD for one additional chunk ring
            // near the camera at Gibraltar. No new height or collision data.
            level = std::max(level - (gibraltarLand ? 2 : 1), 0);
            level = std::max(0, _iMaxLevel - level);
		}

        TerrainMeshModel* terrainMeshModel = operator[](level);

        if (terrainMeshModel->chunkInFrustum(i, mat.GetFrustum()) &&
            terrainMeshModel->InFrustum(mat.GetFrustum()))
            terrainMeshModel->RenderIndex(r, i);
	}

    // The shader is shared with aircraft, runway meshes and other scenery.
    if (enhancedLand)
        shader.setUniformValue("gibraltarLandEnabled", 0);

    if (renderGroundDetail)
    {
        shader.setUniformValue("groundDetailEnabled", 0);
        glFunctions().glActiveTexture(GL_TEXTURE0 + groundDetailUnit);
        _groundDetail.release();
        glFunctions().glActiveTexture(GL_TEXTURE0);
    }
}

void MipMapTerrainMeshModel::RenderChildren(Renderer *r, unsigned int shadowMapCount) const
{
    OpenGLPipeline& mat = OpenGLPipeline::Get(r->camID);

    for (const ChildMeshModel& it : _childrenModels)
	{
		mat.Push();
		mat.GetModel().TranslateLocation(it.location);
        mat.bindMatrices(r->progId());

		if (it.meshModel->InFrustum(mat.GetFrustum()))
		{
            for (unsigned int shadowID = r->camID + 1; shadowID <= r->camID + shadowMapCount; ++shadowID)
			{
				OpenGLPipeline::Get(shadowID).Push();
				OpenGLPipeline::Get(shadowID).GetModel().TranslateLocation(it.location);
                OpenGLPipeline::Get(shadowID).ApplyLightBPMV(r->progId());
			}

            auto* performance = r->performance();
            const auto before = performance ? performance->drawCount() : 0;
            it.meshModel->Render(r);
            if (performance)
                performance->recordMeshSince(before);

            for (unsigned int shadowID = r->camID + 1; shadowID <= r->camID + shadowMapCount; ++shadowID)
			{
				OpenGLPipeline::Get(shadowID).Pop();
                OpenGLPipeline::Get(shadowID).ApplyLightBPMV(r->progId());
			}
		}

		mat.Pop();
	}
}

GPSLocation MipMapTerrainMeshModel::GetLocation() const
{
	return _scaledHeightData.GetLocation();
}

bool MipMapTerrainMeshModel::getHeightFromPosition(const GPSLocation& gpsLocation, HeightData& heightData) const
{
	return _scaledHeightData.getHeightFromPosition(gpsLocation, heightData);
}

float MipMapTerrainMeshModel::surfaceElevation(const GPSLocation& location) const
{
    return _scaledHeightData(location);
}

void MipMapTerrainMeshModel::attachModel(MeshModel & model, GPSLocation location, float fDisplacement)
{
	_scaledHeightData.Build();

	GPSModelTransform modelTransform(location);

	for (size_t i = 0; i < model.size(); i++)
	{
        for (size_t vertexIdx = 0; vertexIdx < model[i]->_meshData.vertexSize(); vertexIdx++)
		{
            Vector3F itVertex = model[i]->_meshData.getVertex(vertexIdx);

            Vector3F vN(0, 1.0f, 0);
			GPSLocation newLocation(location + itVertex);

			if (model[i]->hasNormalFlag())
			{
				vN = _scaledHeightData.GetNormal(newLocation);
                model[i]->_meshData.setNormal(vertexIdx, vN);
			}

			itVertex.y += surfaceElevation(newLocation);
			itVertex = modelTransform.LocalFlatToLocal(itVertex + fDisplacement * vN);
            model[i]->_meshData.setVertex(vertexIdx, itVertex);
		}
	}

	model.calcBoundingBox();
	_childrenModels.push_back(ChildMeshModel(location, &model));
}
