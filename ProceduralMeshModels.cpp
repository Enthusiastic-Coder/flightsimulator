#include "stdafx.h"
#include "ProceduralMeshModels.h"
#include "MeshGroupObject.h"
#include "MipMapTerrainMeshModelCollection.h"
#include <algorithm>
#include <cmath>
#include <sstream>

namespace
{
void configureRunwayTextureFiltering(OpenGLTexture2D* texture)
{
    auto* context = QOpenGLContext::currentContext();
    if (texture && context && context->hasExtension(QByteArrayLiteral("GL_EXT_texture_filter_anisotropic")))
    {
        GLfloat maximum = 1.0f;
        glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &maximum);
        texture->bind();
        glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, std::min(16.0f, maximum));
        OpenGLTexture2D::unBind();
    }
}
}

void SimpleRunwayMeshModel::Build(float fHdg, float fWidth, float fLength, float fMaxDim, bool exactDimensions)
{
    std::stringstream ss;
    ss << "runway:" << fHdg << "|width:" << fWidth << "|Length:" << fLength;

    setName(ss.str());
    MeshGroupObject* group = addGroup("SimpleRunwayMeshGroup");

    QuarternionF qHdg = MathSupport<float>::MakeQHeading(fHdg);

    const int iWidthSteps = exactDimensions ? static_cast<int>(std::ceil(fWidth / fMaxDim)) + 1 : fWidth / fMaxDim;
    const int iHeightSteps = exactDimensions ? static_cast<int>(std::ceil(fLength / fMaxDim)) + 1 : fLength / fMaxDim;
    const float widthStep = exactDimensions ? fWidth / (iWidthSteps - 1) : fMaxDim;
    const float lengthStep = exactDimensions ? fLength / (iHeightSteps - 1) : fMaxDim;

    for (int z = 0; z < iHeightSteps; z++)
    {
        for (int x = 0; x < iWidthSteps; x++)
        {
            group->_meshData.addVertex(QVRotate(qHdg, Vector3F(x * widthStep, 0, -z * lengthStep)));
            group->_meshData.addNormal(0, 1, 0);
            group->_meshData.addTexture(float(x) / (iWidthSteps - 1)*_kU, float(z) / (iHeightSteps - 1)*_kV);
        }
    }

    for (int z = 0; z < iHeightSteps - 1; z++)
    {
        for (int x = 0; x < iWidthSteps - 1; x++)
        {
            group->_meshData.addIndex(iWidthSteps * (z + 1) + x);
            group->_meshData.addIndex(iWidthSteps * z + x);
            group->_meshData.addIndex(iWidthSteps  * z + x + 1);

            group->_meshData.addIndex(iWidthSteps * (z + 1) + x);
            group->_meshData.addIndex(iWidthSteps  * z + x + 1);
            group->_meshData.addIndex(iWidthSteps  * (z + 1) + x + 1);
        }
    }

    group->setVertexFlag();
    group->setNormalFlag();
    group->setTexCoordFlag();
    group->setIndexFlag();

    std::string rootFolder(ROOT_APP_DIRECTORY);

    //addTextureFilename(rootFolder, "runway_strip.png", GL_NEAREST);
    //addTextureFilename(rootFolder, "airport_layout.png", GL_NEAREST);

    MeshSurfaceObject* surface = group->addSurface();

    surface->setDiffuse(Vector3F(0.85f, 0.85f, 0.85f));
    surface->setSpecular(Vector3F(0.9, 0.9, 0.9));
    surface->setShininess(32);
    const int textureIndex = getTextureIdx(rootFolder, _textureName, _textureMinification);
    surface->setTextureIdx(textureIndex);
    if (_textureMinification == GL_LINEAR_MIPMAP_LINEAR)
        configureRunwayTextureFiltering(getTextureObjects()[textureIndex]);

    MeshObject* mesh = surface->addMesh();
    mesh->setPrimitveType(GL_TRIANGLES);
    mesh->setCountOffset(group->_meshData.indexSize(), 0);

    calcBoundingBox();
}

void SimpleRunwayMeshModel::setTextureName(std::string strName, int minification)
{
    _textureName = strName;
    _textureMinification = minification;
}

void SimpleRunwayMeshModel::setTextureMag(float u, float v)
{
	_kU = u;
	_kV = v;
}

void TaxiwayMeshModel::addRoute(const std::vector<Vector3F>& centreline, float width)
{
    if (centreline.size() < 2)
        return;

    constexpr int verticesAcross = 3;
    constexpr float repeatLength = 48.0f;
    auto* group = addGroup("Taxiway");
    auto& data = group->_meshData;
    float distance = 0.0f;

    for (std::size_t row = 0; row < centreline.size(); ++row)
    {
        const auto& point = centreline[row];
        const auto& previous = centreline[row == 0 ? 0 : row - 1];
        const auto& next = centreline[std::min(row + 1, centreline.size() - 1)];
        const auto tangent = (next - previous).Unit();
        const Vector3F across(-tangent.z, 0, tangent.x);
        distance += (point - previous).MagnitudeXZ();

        for (int column = 0; column < verticesAcross; ++column)
        {
            const float u = static_cast<float>(column) / (verticesAcross - 1);
            data.addVertex(point + across * ((u - 0.5f) * width));
            data.addNormal(0, 1, 0);
            data.addTexture(u, distance / repeatLength);
        }
    }

    for (std::size_t row = 1; row < centreline.size(); ++row)
    {
        for (int column = 0; column < verticesAcross - 1; ++column)
        {
            const auto left = static_cast<unsigned short>((row - 1) * verticesAcross + column);
            const auto nextLeft = static_cast<unsigned short>(left + verticesAcross);
            data.addIndex(nextLeft);
            data.addIndex(left);
            data.addIndex(left + 1);
            data.addIndex(nextLeft);
            data.addIndex(left + 1);
            data.addIndex(nextLeft + 1);
        }
    }

    group->setVertexFlag();
    group->setNormalFlag();
    group->setTexCoordFlag();
    group->setIndexFlag();

    auto* surface = group->addSurface();
    surface->setDiffuse(Vector3F(0.88f, 0.88f, 0.88f));
    surface->setSpecular(Vector3F(0.1f, 0.1f, 0.1f));
    surface->setShininess(16);
    const int textureIndex = getTextureIdx(ROOT_APP_DIRECTORY, "heathrow_taxiway.png", GL_LINEAR_MIPMAP_LINEAR);
    surface->setTextureIdx(textureIndex);
    configureRunwayTextureFiltering(getTextureObjects()[textureIndex]);

    auto* mesh = surface->addMesh();
    mesh->setPrimitveType(GL_TRIANGLES);
    mesh->setCountOffset(data.indexSize(), 0);
    calcBoundingBox();
}

/////////////////
void SimplePlaneMeshModel::Build(int iWidth, int iHeight, float fInterval, unsigned char r, unsigned char g, unsigned char b, float fHdg)
{
    std::stringstream ss;
    ss << "SimplePlaneMeshModel|width:" << iWidth << "|height:" << iHeight << "|fInterval:" << fInterval;
    ss << "|Color:" << r << "," << g << "," << b;

    setName(ss.str());

    QuarternionF qHdg = MathSupport<float>::MakeQHeading(fHdg);

    MeshGroupObject* group = addGroup("Plane");
    group->setVertexFlag();
    group->setNormalFlag();
    group->setIndexFlag();

    for (int z = 0; z <= iHeight; z++)
    {
        for (int x = 0; x <= iWidth; x++)
        {
            group->_meshData.addVertex(QVRotate(qHdg, Vector3F(x*fInterval, 0, z*fInterval)));
            group->_meshData.addNormal(Vector3F(0, 1, 0));
        }
    }

    for (int z = 0; z < iHeight; z++)
    {
        for (int x = 0; x < iWidth; x++)
        {
            group->_meshData.addIndex((iHeight + 1)*z + x);
            group->_meshData.addIndex((iHeight + 1)*z + x + 1);
            group->_meshData.addIndex((iHeight + 1)*(z + 1) + x);

            group->_meshData.addIndex((iHeight + 1)*z + x + 1);
            group->_meshData.addIndex((iHeight + 1)*(z + 1) + x + 1);
            group->_meshData.addIndex((iHeight + 1)*(z + 1) + x);
        }
    }

    MeshSurfaceObject* surface = group->addSurface();

    surface->setDiffuse(Vector3F(r / 255.0f, g/ 255.0f, b / 255.0f));
    surface->setSpecular(Vector3F(0.5, 0.5, 0.5));
    surface->setShininess(32);

    MeshObject* mesh = surface->addMesh();
    mesh->setPrimitveType(GL_TRIANGLES);
    mesh->setCountOffset(group->_meshData.indexSize(), 0);

    calcBoundingBox();
}

void CircularRunwayMeshModel::Build(float fHeight, float fRadius, float fWidth, float fBank, float fMaxDim)
{
	std::stringstream ss;
	ss << "CRMM->";
	ss << "|fHeight:" << fHeight;
	ss << "|fRadius:" << fRadius;
	ss << "|fWidth:" << fWidth;
	ss << "|fBank:" << fBank;
	ss << "|fMaxDim:" << fMaxDim;

	_roadBoundaryLayout.clear();

	setName(ss.str());
	MeshGroupObject* group = addGroup("Group");

	const float fMaxWidth = fMaxDim / 4;
	const float totalDeg = 360.0f;
	float fLength = 2 * M_PI * fRadius;
	const float textureRepeats = std::max(1.0f, std::round(fLength / 240.0f));
	int iWidthSteps = fWidth / fMaxWidth;
	int iHeightSteps = fLength / fMaxDim;

	Vector3F p(-fRadius, fHeight, 0);
	Vector3F d(0, 0, -fMaxDim);
	Vector3F dSide(fMaxWidth,0,0);
	auto qForwards = MathSupport<float>::MakeQHeading(totalDeg / (iHeightSteps-1));

	for (int z = 0; z < iHeightSteps; z++)
	{
		auto qHdg = MathSupport<float>::MakeQHeading(z*totalDeg / (iHeightSteps-1));

		Vector3F pSide = p;

		for (int x = 0; x < iWidthSteps; x++)
		{
			auto qBank = MathSupport<float>::MakeQBank(fBank* (1-float(x)/ (iWidthSteps-1)));
			Vector3F sideWaysShift = QVRotate(qHdg*qBank, dSide);

			group->_meshData.addVertex( pSide );
			group->_meshData.addNormal(0, 1, 0);
			group->_meshData.addTexture(float(x) / (iWidthSteps - 1), float(z) / (iHeightSteps - 1) * textureRepeats);

			pSide += sideWaysShift;
		}

		d = QVRotate(qForwards, d);
		p += d;
	}

	QuadPlaneBoundaryT boundary;

	for (int z = 0; z < iHeightSteps - 1; z++)
	{
		for (int x = 0; x < iWidthSteps - 1; x++)
		{
			int idx[6];
			idx[0] = iWidthSteps * (z + 1) + x;
			idx[1] = iWidthSteps * z + x;
			idx[2] = iWidthSteps  * z + x + 1;

			idx[3] = idx[0];
			idx[4] = idx[2];
			idx[5] = iWidthSteps  * (z + 1) + x + 1;

			for (int i = 0; i < 6; ++i)
				group->_meshData.addIndex(idx[i]);

			boundary[0] = group->_meshData.getVertex(idx[0]);
			boundary[1] = group->_meshData.getVertex(idx[1]);
			boundary[2] = group->_meshData.getVertex(idx[2]);
			boundary[3] = group->_meshData.getVertex(idx[5]);

			_roadBoundaryLayout.push_back(boundary);
		}
	}

	group->setVertexFlag();
	group->setNormalFlag();
	group->setTexCoordFlag();
	group->setIndexFlag();

	std::string rootFolder(ROOT_APP_DIRECTORY);

	MeshSurfaceObject* surface = group->addSurface();

	surface->setDiffuse(Vector3F(0.95f, 0.95f, 0.95f));
	surface->setSpecular(Vector3F(0.9, 0.9, 0.9));
	surface->setShininess(32);
	const int textureIndex = getTextureIdx(rootFolder, _textureName, GL_LINEAR_MIPMAP_LINEAR);
	surface->setTextureIdx(textureIndex);
	configureRunwayTextureFiltering(getTextureObjects()[textureIndex]);

	MeshObject* mesh = surface->addMesh();
	mesh->setPrimitveType(GL_TRIANGLES);
	mesh->setCountOffset(group->_meshData.indexSize(), 0);

	calcBoundingBox();
}

void CircularRunwayMeshModel::setTextureName(std::string strName)
{
	_textureName = strName;
}

const std::vector<QuadPlaneBoundaryT>& CircularRunwayMeshModel::getBoundary() const
{
	return _roadBoundaryLayout;
}
