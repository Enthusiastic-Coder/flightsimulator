#include "stdafx.h"
#include <stdlib.h>
#include <string> 
#include <algorithm>
#include <fstream>
#include "MipMapTerrainMeshModelCollection.h"
#include "MipMapTerrainMeshModel.h"
#include "OpenGLRenderer.h"
#include "FramePerformance.h"
#include "OpenGLPipeline.h"
#include "OceanReference.h"
#include "GibraltarLayout.h"
#include <QOpenGLShaderProgram>

size_t MipMapTerrainMeshModelCollection::size() const
{
	return _collection.size();
}

void MipMapTerrainMeshModelCollection::Render(Renderer *args, bool bLand, bool bReflection, unsigned int shadowMapCount, const GPSLocation& cameraPos)
{
    OpenGLPipeline& mat = OpenGLPipeline::Get(args->camID);

	float fDiff(0.01);

	mat.GetProjection().Top().m34 += fDiff;

    glEnable(GL_STENCIL_TEST);

	if (!bLand)
	{
		glStencilFunc(GL_EQUAL, 0, 0xFF);
		glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
	}
	else
	{
		glStencilFunc(GL_ALWAYS, 1, 0xFF);
		glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
	}

    for (const auto& it : _collection)
	{
		mat.Push();

        for (unsigned int shadowID = args->camID + 1; shadowID <= args->camID + shadowMapCount; ++shadowID)
		{
			OpenGLPipeline::Get(shadowID).Push();
            OpenGLPipeline::Get(shadowID).GetModel().TranslateLocation(it->GetLocation());
            OpenGLPipeline::Get(shadowID).ApplyLightBPMV(args->progId());
		}

		GPSLocation loc = it->GetLocation();
        if (!bLand && args->progId().uniformLocation("oceanTileOrigin") >= 0)
        {
            const auto origin = GibraltarOcean::metres(loc._lat, loc._lng);
            // Sea UVs are degree offsets multiplied by GetMaxDistance()/50.
            // Undo that exact scaling and use a single regional frame across both tiles.
            const auto span = loc.offSetTo(loc + GPSLocation(1, 1));
            args->progId().setUniformValue("oceanTileOrigin", float(origin.x), float(origin.y));
            args->progId().setUniformValue("oceanUVToMetres",
                float(50.0 * GibraltarOcean::metresPerLongitudeDegree / span.x),
                float(50.0 * GibraltarOcean::metresPerLatitudeDegree / span.z));
        }


        mat.GetModel().TranslateLocation(loc);
		
		if (bReflection)
		{
			mat.GetModel().Scale(1, -1, 1);
		}

        mat.bindMatrices(args->progId());

        auto* performance = args->performance();
        const auto before = performance ? performance->drawCount() : 0;
        it->Render(args, bLand, cameraPos);
        if (performance)
            performance->recordMeshSince(before);

        for (unsigned int shadowID = args->camID + 1; shadowID <= args->camID + shadowMapCount; ++shadowID)
		{
			OpenGLPipeline::Get(shadowID).Pop();
            OpenGLPipeline::Get(shadowID).ApplyLightBPMV(args->progId());
		}

		mat.Pop();
	}

    glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
	mat.GetProjection().Top().m34 -= fDiff;
	glDisable(GL_STENCIL_TEST);
}

void MipMapTerrainMeshModelCollection::RenderChildren(Renderer* r, unsigned int shadowMapCount, const GPSLocation& cameraPos)
{
    for (const auto& it : _collection)
        it->RenderChildren(r, shadowMapCount);
}

bool MipMapTerrainMeshModelCollection::load(const std::string& tile, int terrainDimensions, int mipmapLevel)
{
    auto mesh = std::make_unique<MipMapTerrainMeshModel>();
    std::string cacheName = tile;
    if (tile == GibraltarLayout::runwayTerrainTile)
    {
        cacheName += std::string(".") + GibraltarLayout::runwayTerrainCacheVersion
            + "-" + std::to_string(GibraltarLayout::runwayElevationMetres) + "m";
    }
    const auto cachePath = OUTPUT_SRTM3_ROOT_FOLDER_CACHE + cacheName + ".data";
    std::ifstream input(cachePath, std::ios::binary);
    if (input)
    {
        BinaryReadStream stream(input);
        mesh->Read(&stream);
        if (input.fail() || mesh->empty() || !mesh->hasGroundTexture())
            mesh = std::make_unique<MipMapTerrainMeshModel>();
    }
    if (mesh->empty())
    {
        if (!mesh->Load(tile, terrainDimensions))
            return false;

        mesh->Build(terrainDimensions, mipmapLevel);
        std::ofstream output(cachePath, std::ios::binary | std::ios::trunc);
        if (output)
        {
            BinaryWriteStream stream(output);
            mesh->Write(&stream);
        }
    }
    _collection.push_back(std::move(mesh));
    return true;
}

void MipMapTerrainMeshModelCollection::BuildVertexBuffers()
{
    for(const auto& it : _collection )
		it->BuildVertexBuffers();
}

MipMapTerrainMeshModel* MipMapTerrainMeshModelCollection::operator[](size_t idx )
{
    return _collection[idx].get();
}

bool MipMapTerrainMeshModelCollection::getHeightFromPosition( const GPSLocation& gpsLocation, HeightData& heightData ) const
{
    for( const auto& it : _collection )
    {
        if( it->getHeightFromPosition( gpsLocation, heightData ) )
			return true;
    }

	return false;
}

