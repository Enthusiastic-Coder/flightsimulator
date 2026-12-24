#include "stdafx.h"
#include "OpenGLRenderer.h"
#include "FramePerformance.h"
#include "OpenGLPipeline.h"
#include <QOpenGLBuffer>
#include <QOpenGLTexture>
#include <QOpenGLShaderProgram>
#include <cstddef>
#include <QtLogging>

void Renderer::useProgram(QOpenGLShaderProgram& program)
{
    if (!program.bind())
        qWarning("Could not bind shader program %u: %s", program.programId(), qPrintable(program.log()));
    else if (_performance)
        _performance->recordShader();
    _progId = &program;
}

void Renderer::releaseProgram()
{
    if (_progId)
        _progId->release();
    _progId = nullptr;
}

QOpenGLShaderProgram& Renderer::progId()
{
    Q_ASSERT(_progId);
    return *_progId;
}

void Renderer::Render()
{
    if (_bufferBindingFailed)
        return;

    if (_bElementsIndex)
    {
        const void* indices = _indexBufferIsLocal
            ? static_cast<const void*>(_indexBufferPtr + _offset)
            : reinterpret_cast<const void*>(static_cast<std::size_t>(_offset) * sizeof(unsigned short));
        glDrawElements(_primitiveType, _count, GL_UNSIGNED_SHORT, indices);
    }
    else
        glDrawArrays(_primitiveType, _offset, _count);
    countDraw(_primitiveType, _count);
}

void Renderer::countDraw(GLenum mode, unsigned int count)
{
    if (_performance)
        _performance->recordDraw(mode, count);
}

void Renderer::bindMaterial(Vector3F& diffuseColor, Vector3F& specularColor, float shininess)
{
    Vector4F materialDiffuse = diffuseColor * fLightingFraction;
    Vector4F materialSpecular = specularColor * fLightingFraction;

    materialDiffuse.w = 1.0f;
    materialSpecular.w = 1.0f;

    OpenGLPipeline::ApplyMaterialToShader(progId(), materialDiffuse, materialDiffuse, materialSpecular, shininess);

    Vector4F lightDiffuse( fLightingFraction, fLightingFraction, fLightingFraction, 1.0f);

    OpenGLPipeline::ApplyLightToShader(progId(), lightDiffuse, lightDiffuse, lightDiffuse, shininess);
}

void Renderer::bindTexture(QOpenGLTexture* tex)
{
    if (tex)
    {
        (_pTexture2D = tex)->bind();
        if (_performance)
            _performance->recordTexture();
    }
}

void Renderer::bindGenericBuffer(VertexType attribType, int attribSize, const float* data, QOpenGLBuffer* buffer)
{
    int attribId = -1;

    if( attribType == Vertex)
        attribId = _vertexAttribId = OpenGLPipeline::GetVertexAttribId(progId());

    else if( attribType == Color)
        attribId = _colorAttribId = OpenGLPipeline::GetColorAttribId(progId());

    else if( attribType == Normal)
        attribId = _normalAttribId = OpenGLPipeline::GetNormalAttribId(progId());

    else if( attribType == TexCoord)
        attribId = _texCoordAttribId = OpenGLPipeline::GetTextureAttribId(progId());

    if( attribId == -1)
        return;

    if (buffer)
    {
        if (!buffer->bind())
        {
            _bufferBindingFailed = true;
            return;
        }
    }
    else
        QOpenGLBuffer::release(QOpenGLBuffer::VertexBuffer);

    glFunctions().glEnableVertexAttribArray(attribId);
    glFunctions().glVertexAttribPointer(attribId, attribSize, GL_FLOAT, GL_FALSE, 0, data);
}

void Renderer::unBindBuffers()
{  
    if( _vertexAttribId != -1 )
    {
        glFunctions().glDisableVertexAttribArray(_vertexAttribId);
        _vertexAttribId = -1;
    }

    if( _colorAttribId != -1 )
    {
        glFunctions().glDisableVertexAttribArray(_colorAttribId);
        _colorAttribId = -1;
    }

    if( _normalAttribId != -1 )
    {
        glFunctions().glDisableVertexAttribArray(_normalAttribId);
        _normalAttribId = -1;
    }
    if( _texCoordAttribId != -1 )
    {
        glFunctions().glDisableVertexAttribArray(_texCoordAttribId);
        _texCoordAttribId = -1;
    }

    QOpenGLBuffer::release(QOpenGLBuffer::VertexBuffer);
    QOpenGLBuffer::release(QOpenGLBuffer::IndexBuffer);
    _bufferBindingFailed = false;
}

void Renderer::unBindTexture()
{
    if(_pTexture2D != 0)
    {
        glBindTexture(GL_TEXTURE_2D, 0);
        _pTexture2D = 0;
    }
}

void Renderer::bindVertex(VertexType attribType, int attribSize, const float *buffer)
{
    bindGenericBuffer(attribType, attribSize, buffer, nullptr);
}

void Renderer::bindVertex(VertexType attribType, int attribSize, QOpenGLBuffer *buffer)
{
    bindGenericBuffer(attribType, attribSize, nullptr, buffer);
}

void Renderer::bindIndex(const unsigned short* buffer)
{
    QOpenGLBuffer::release(QOpenGLBuffer::IndexBuffer);
    _indexBufferPtr = buffer;
    _indexBufferIsLocal = true;
}

void Renderer::bindIndex(QOpenGLBuffer *buffer)
{
    _indexBufferIsLocal = false;
    _indexBufferPtr = 0;
    _bufferBindingFailed |= !buffer->bind();
}

void Renderer::setVertexCountOffset(int count, int offSet)
{
    _count = count;
    _offset = offSet;
}

void Renderer::setUseIndex(bool bUseIndex)
{
    _bElementsIndex = bUseIndex;
}

void Renderer::setPrimitiveType(int type)
{
    _primitiveType = type;
}

void Renderer::clearPrimitive()
{
    _count =0;
    _offset =0;
    _primitiveType = 0;
}


