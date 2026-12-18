#include "stdafx.h"
#include "MeshModel.h"
#include "MeshGroupObject.h"
#include "TextureManager.h"
#include "OpenGLRenderer.h"

#include "MeshHelper.h"
#include <memory>

MeshModel::~MeshModel()
{
    for (auto* entry : _objects)
        delete entry;
    clearTextures();
}

MeshModel::MeshModel(std::string sName) :
    _sName(sName)
{
    addNullTexture();
}

MeshGroupObject* MeshModel::addGroup(std::string name)
{
    _objects.push_back(factoryGroupObject(name, getName()));
    return _objects.back();
}

void MeshModel::addNullTexture()
{
    _textureObjects.push_back(nullptr);
    _textureFiles.emplace_back();
}

std::vector<QOpenGLTexture*>& MeshModel::getTextureObjects()
{
    return _textureObjects;
}

void MeshModel::clearTextures()
{
    for (size_t i = 0; i < _textureObjects.size(); ++i)
    {
        const auto shared = _sharedTextures.find(i);
        if (shared == _sharedTextures.end())
            delete _textureObjects[i];
        else
            OpenGLTextureManager::get().release(shared->second);
    }
    _textureObjects.clear();
    _textureFiles.clear();
    _sharedTextures.clear();
}

void MeshModel::readTextures(IReadStream& stream)
{
    clearTextures();
    size_t count = 0;
    stream.Read(count);
    _textureObjects.resize(count, nullptr);
    _textureFiles.resize(count);
    for (size_t i = 0; i < count; ++i)
    {
        auto texture = std::make_unique<QOpenGLTexture>(QOpenGLTexture::Target2D);
        _textureFiles[i] = TextureLoader::readTexture(stream, *texture);
        if (texture->isCreated())
            _textureObjects[i] = texture.release();
    }
}

void MeshModel::writeTextures(IWriteStream& stream) const
{
    stream.Write(_textureObjects.size());
    for (size_t i = 0; i < _textureObjects.size(); ++i)
        TextureLoader::writeTexture(stream, _textureFiles[i]);
}

int MeshModel::getTextureIdx(std::string sRootDir, std::string sFilename, int minification)
{
    std::transform(sFilename.begin(), sFilename.end(), sFilename.begin(), tolower);

    if (const auto existing = _textureMapNames.find(sFilename); existing != _textureMapNames.end())
        return existing->second;

    const auto filename = sRootDir + "/Textures/" + sFilename;
    auto* texture = OpenGLTextureManager::get().getImage(filename, minification);
    const auto index = _textureObjects.size();
    _textureMapNames[sFilename] = static_cast<int>(index);
    _textureObjects.push_back(texture);
    _textureFiles.push_back({filename,
        texture ? texture->minificationFilter() : static_cast<QOpenGLTexture::Filter>(minification),
        texture ? texture->wrapMode(QOpenGLTexture::DirectionS) : QOpenGLTexture::Repeat});
    if (texture)
        _sharedTextures.emplace(index, filename);
    return static_cast<int>(index);
}

void MeshModel::Render(Renderer* r)
{
    for (size_t i = 0; i < _objects.size(); ++i)
        RenderIndex(r, i);
}

void MeshModel::RenderIndex(Renderer* r, size_t idx)
{
    MeshGroupObject* obj = _objects[idx];
    obj->Render(r, getTextureObjects());
}

size_t MeshModel::size() const
{
	return _objects.size();
}

MeshGroupObject* MeshModel::operator[](int idx)
{
    return _objects[idx];
}

BoundingBox MeshModel::getBoundingBox() const
{
    return _args._BoundingBox;
}

std::string MeshModel::getName() const
{
	return _sName;
}

float MeshModel::getArea()
{
    return _args._fTotalArea;
}

size_t MeshModel::getPolyCount()
{
    return _args._polyCount;
}

float MeshModel::getVolume()
{
    return _args._fTotalVol;
}

Vector3F MeshModel::getCentroidPt()
{
    return _args._centroidLocation;
}

void MeshModel::setName(std::string sName)
{
    _sName = sName;
}

MeshGroupObject *MeshModel::factoryGroupObject(std::string name, std::string parent)
{
    return new MeshGroupObject(name, parent);
}

bool MeshModel::InFrustum(const Frustum& f)
{
	return getBoundingBox().InFrustum(f);
}

bool MeshModel::BuildVertexBuffers(GLenum usage)
{
	bool bOk(true);

    for (MeshGroupObject* it : _objects)
        bOk &= it->BuildVertexBuffers(usage);

	return bOk;
}

void MeshModel::calcMomentOfInertia(MassChannel &mc)
{
    for (MeshGroupObject* it : _objects)
		it->calcMomentOfInertia(mc);

	mc.Distribute();

    for (MeshGroupObject* it : _objects)
		it->calcMomentOfInertia(mc);
}

void MeshModel::calcBoundingBox()
{
	Vector3F minV, maxV;

    _args._centroidLocation.Reset();
    BoundingBox& bb = _args._BoundingBox;

    for (MeshGroupObject* it : _objects)
	{
        it->calcBoundingBox(&_args);

        if (it == *_objects.begin())
		{
			minV = bb.getMin();
			maxV = bb.getMax();
		}
		else
		{
            minV.x = std::min(minV.x, bb.getMin().x);
            minV.y = std::min(minV.y, bb.getMin().y);
            minV.z = std::min(minV.z, bb.getMin().z);

            maxV.x = std::max(maxV.x, bb.getMax().x);
            maxV.y = std::max(maxV.y, bb.getMax().y);
            maxV.z = std::max(maxV.z, bb.getMax().z);
		}
	}

    bb.setLimits(minV, maxV);

    MeshHelper::normalizeCentroid(_args._centroidLocation, _args._fTotalArea, _args._polyCount);
}


