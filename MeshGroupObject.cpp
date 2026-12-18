#include "stdafx.h"
#include "OpenGLRenderer.h"
#include "MeshGroupObject.h"
#include "MeshSurfaceObject.h"
#include "MeshModelArgs.h"
#include <limits>
#include <iostream>

#include "MeshHelper.h"

MeshGroupObject::~MeshGroupObject()
{
    for (auto* entry : _meshObjects)
        delete entry;
}

MeshGroupObject::MeshGroupObject(std::string sName, std::string sParentName) :
    _BufferFlags(BufferFlags_None),
    _sParentName(sParentName),
    _sName(sName),
    //_PlaneData(_meshData.vertexData),
    _bMOISkip(false)
{

}

MeshSurfaceObject* MeshGroupObject::addSurface()
{
    _meshObjects.push_back(new MeshSurfaceObject);
    return _meshObjects.back();
}

void MeshGroupObject::calcMomentOfInertia(MassChannel &mc)
{
	if (_bMOISkip)
		return;

    for (MeshSurfaceObject* it : _meshObjects)
        it->calcMomentOfInertia(mc, _meshData.vertexPtr(), (unsigned short*)_meshData.indexPtr());
}

void MeshGroupObject::calcBoundingBox(MeshModelArgs* args)
{
    args->_BoundingBox = MeshHelper::calcBoundingBox((const Vector3F*) _meshData.vertexPtr(), _meshData.vertexSize());

    for (MeshSurfaceObject *it : _meshObjects)
	{
        if (_BufferFlags & BufferFlags_Index && _meshData.indexSize())
            it->calcBoundingBox(args, _meshData.vertexPtr(), (const unsigned short*) _meshData.indexPtr());
		else
            it->calcBoundingBox(args, _meshData.vertexPtr(), 0);
	}
}

void MeshGroupObject::setMOISkipFlag(bool bValue)
{
	_bMOISkip = bValue;
}

void MeshGroupObject::setVertexFlag()
{
    (int&)_BufferFlags |= BufferFlags_Vertex;
}

void MeshGroupObject::setColorFag()
{
    (int&)_BufferFlags |= BufferFlags_Color;
}

void MeshGroupObject::setNormalFlag()
{
	(int&)_BufferFlags |= BufferFlags_Normal;
}

void MeshGroupObject::setTexCoordFlag()
{
	(int&)_BufferFlags |= BufferFlags_Texture;
}

void MeshGroupObject::setIndexFlag()
{
	(int&)_BufferFlags |= BufferFlags_Index;
}

bool MeshGroupObject::hasVertexFlag() const
{
    return _BufferFlags & BufferFlags_Vertex;
}

bool MeshGroupObject::hasColorFlag() const
{
    return _BufferFlags & BufferFlags_Color;
}

bool MeshGroupObject::hasNormalFlag() const
{
    return _BufferFlags & BufferFlags_Normal;
}

bool MeshGroupObject::hasTexCoordFlag() const
{
    return _BufferFlags & BufferFlags_Texture;
}

bool MeshGroupObject::hasIndexFlag() const
{
    return _BufferFlags & BufferFlags_Index;
}

bool MeshGroupObject::BuildVertexBuffers(GLenum usage, bool bClearMesh)
{
    //std::cout << "Building OpenGL Buffers : " << _sParentName << ":" << _sName << std::endl;

    if (_BufferFlags & BufferFlags_Vertex && _meshData.vertexSize() == 0)
		return false;

    if( _BufferFlags & BufferFlags_Color && _meshData.colorSize() ==0)
        return false;

    if (_BufferFlags & BufferFlags_Normal && _meshData.normalSize() == 0)
		return false;

    if (_BufferFlags & BufferFlags_Texture && _meshData.textureSize() == 0)
		return false;

    if (_BufferFlags & BufferFlags_Index && _meshData.indexSize() == 0)
		return false;

    const auto upload = [usage](QOpenGLBuffer& buffer, const void* data, size_t count, size_t stride) {
        if (count > std::numeric_limits<int>::max() / stride || !buffer.create() || !buffer.bind())
        {
            buffer.destroy();
            return false;
        }

        buffer.setUsagePattern(static_cast<QOpenGLBuffer::UsagePattern>(usage));
        buffer.allocate(data, static_cast<int>(count * stride));
        const bool uploaded = glGetError() == GL_NO_ERROR;
        buffer.release();
        if (!uploaded)
            buffer.destroy();
        return uploaded;
    };

    bool bOk = true;
    if (hasVertexFlag())
    {
        bOk &= upload(_VertexBuffer, _meshData.vertexPtr(), _meshData.vertexSize(), sizeof(Vector3F));
        if (_meshData.vertexSize() > std::numeric_limits<unsigned short>::max())
            std::cout << ":" << _sName << " : WARNING vertex count exceeded limit of " << std::numeric_limits<unsigned short>::max() << std::endl;
    }
    if (hasColorFlag())
        bOk &= upload(_ColorBuffer, _meshData.colorPtr(), _meshData.colorSize(), sizeof(Vector4F));
    if (hasNormalFlag())
        bOk &= upload(_NormalBuffer, _meshData.normalPtr(), _meshData.normalSize(), sizeof(Vector3F));
    if (hasTexCoordFlag())
        bOk &= upload(_TexCoordBuffer, _meshData.texturePtr(), _meshData.textureSize(), sizeof(std::pair<float, float>));
    if (hasIndexFlag())
        bOk &= upload(_IndicesBuffer, _meshData.indexPtr(), _meshData.indexSize(), sizeof(unsigned short));

    if (bOk && bClearMesh)
        _meshData.clear();

    return bOk;
}

void MeshGroupObject::setPlaneFlag()
{
    (int&)_BufferFlags |= BufferFlags_Plane;
}

std::string MeshGroupObject::getName() const
{
	return _sName;
}

size_t MeshGroupObject::getTextureCount() const
{
    return _meshData.textureSize();
}

bool MeshGroupObject::getHeightFromPosition(const GPSLocation & gpsLocation, HeightData & heightData) const
{
	// e.g. aircraft carrier.
	return false;
}

void MeshGroupObject::Render(Renderer* r, std::vector<QOpenGLTexture*>& textureObjects)
{
    if( hasVertexFlag() )
        if( _VertexBuffer.isCreated())
            r->bindVertex( Renderer::Vertex, 3, &_VertexBuffer);
        else
            r->bindVertex( Renderer::Vertex, 3, _meshData.vertexPtr() );

    if( hasColorFlag() )
        if( _ColorBuffer.isCreated())
            r->bindVertex( Renderer::Color, 4, &_ColorBuffer);
        else
            r->bindVertex( Renderer::Color, 4, _meshData.colorPtr() );

    if( hasNormalFlag() )
        if( _NormalBuffer.isCreated())
            r->bindVertex( Renderer::Normal, 3, &_NormalBuffer);
        else
            r->bindVertex( Renderer::Normal, 3, _meshData.normalPtr() );

    if( hasTexCoordFlag())
        if( _TexCoordBuffer.isCreated())
            r->bindVertex( Renderer::TexCoord, 2, &_TexCoordBuffer);
        else
            r->bindVertex( Renderer::TexCoord, 2, _meshData.texturePtr() );

    if( hasIndexFlag() )
        if( _IndicesBuffer.isCreated())
            r->bindIndex(&_IndicesBuffer);
        else
            r->bindIndex(_meshData.indexPtr());

    r->setUseIndex( (_BufferFlags & BufferFlags_Index) != 0);

    for( MeshSurfaceObject* it : _meshObjects)
        it->Render(r, textureObjects);

    r->unBindBuffers();
}
