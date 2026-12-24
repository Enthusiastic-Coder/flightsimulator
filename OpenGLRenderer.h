#ifndef OPENGLRENDERER_H
#define OPENGLRENDERER_H

#include <QtGui/qopengl.h>
#include <jibbs/vector/vector3.h>

class QOpenGLTexture;
class QOpenGLBuffer;
class QOpenGLShaderProgram;
class FramePerformance;

class Renderer
{
public:
    float dt = 1/30.0f;

    unsigned int camID  = 0;
    float fLightingFraction = 1.0f;

    //Shader Variables
    void useProgram(QOpenGLShaderProgram& program);
    void releaseProgram();
    QOpenGLShaderProgram& progId();

    //Mesh
    void bindMaterial(Vector3F &diffuseColor, Vector3F &specularColor, float shininess);
    void bindTexture(QOpenGLTexture*);
    void unBindBuffers();
    void unBindTexture();

    enum VertexType
    {
        Vertex = 0x1,
        Color = 0x2,
        Normal = 0x4,
        TexCoord = 0x8
    };

    void bindVertex(VertexType attribType, int attribSize, const float* buffer);
    void bindVertex(VertexType attribType, int attribSize, QOpenGLBuffer* buffer);
    void bindIndex(const unsigned short *buffer);
    void bindIndex(QOpenGLBuffer* buffer);

    void setVertexCountOffset(int count, int offSet=0);
    void setUseIndex(bool bUseIndex);
    void setPrimitiveType(int type);
    void clearPrimitive();

    void Render();
    FramePerformance* performance() const { return _performance; }
    void setPerformance(FramePerformance* performance) { _performance = performance; }
    void countDraw(GLenum mode, unsigned int count);


private:
    void bindGenericBuffer(VertexType attribType, int attribSize, const float* data, QOpenGLBuffer* buffer);

    bool _bufferBindingFailed = false;
    FramePerformance* _performance = nullptr;

    bool _indexBufferIsLocal = false;
    const unsigned short* _indexBufferPtr = 0;
    QOpenGLTexture* _pTexture2D = 0;
    QOpenGLShaderProgram* _progId = nullptr;

    bool _bElementsIndex = false;
    unsigned int _count =0;
    unsigned int _offset =0;
    int _primitiveType = 0;

    int _vertexAttribId = -1;
    int _colorAttribId = -1;
    int _normalAttribId = -1;
    int _texCoordAttribId = -1;
};

class OpenGLRenderer : public Renderer
{
};


#endif // OPENGLRENDERER_H
