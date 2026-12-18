#pragma once

#include "MeshModel.h"

class SimpleRunwayMeshModel : public MeshModel
{
public:
	void Build(float fHdg, float fWidth, float fLength, float fMaxDim, bool exactDimensions = false);
	void setTextureName(std::string strName, int minification = GL_NEAREST_MIPMAP_NEAREST);
	void setTextureMag(float u, float v);
private:
	std::string _textureName;
	int _textureMinification = GL_NEAREST_MIPMAP_NEAREST;
	float _kU = 1.0f;
	float _kV = 1.0f;
};

class SimplePlaneMeshModel : public MeshModel
{
public:
	void Build(int iWidth, int iHeight, float fInterval, unsigned char r,
				unsigned char g, unsigned char b, float fHdg);
};

class TaxiwayMeshModel : public MeshModel
{
public:
    void addRoute(const std::vector<Vector3F>& centreline, float width);
};

#include <jibbs/boundary/BoundaryHelperT.h>

class CircularRunwayMeshModel : public MeshModel
{
public:
	void Build( float fHeight, float fRadius, float fWidth, float fBank, float fMaxDim);
	void setTextureName(std::string strName);

	const std::vector<QuadPlaneBoundaryT>& getBoundary() const;

private:
	std::string _textureName;
	std::vector<QuadPlaneBoundaryT> _roadBoundaryLayout;
};
