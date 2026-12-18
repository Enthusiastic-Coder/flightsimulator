#include "stdafx.h"
#include "OpenGLPipeline.h"

#include "OpenGLRenderer.h"
#include <QOpenGLShaderProgram>
#include <QMatrix4x4>
#include <QGenericMatrix>

#include <glm/ext/matrix_clip_space.hpp>
#include <glm/gtc/type_ptr.hpp>

namespace
{
glm::dmat4 toGlm(const Matrix4x4D& matrix)
{
    // The SDK stores rows contiguously. GLM stores columns contiguously.
    return glm::transpose(glm::make_mat4(matrix.ptr()));
}

Matrix4x4D toSdk(const glm::dmat4& matrix)
{
    auto rows = glm::transpose(matrix);
    return Matrix4x4D(glm::value_ptr(rows));
}
}

OpenGLMatrixStack::OpenGLMatrixStack(MatrixType type) :
    _Type(type)
{
    _OpenGLMatrix.push(Matrix4x4D());
    _OpenGLMatrix.top().LoadIdentity();
}

const Matrix4x4D& OpenGLMatrixStack::Top() const
{
    return _OpenGLMatrix.top();
}

Matrix4x4D& OpenGLMatrixStack::Top()
{
    return _OpenGLMatrix.top();
}

void OpenGLMatrixStack::Push()
{
    _OpenGLMatrix.push(_OpenGLMatrix.top());
}

void OpenGLMatrixStack::Pop()
{
    _OpenGLMatrix.pop();
}

void OpenGLMatrixStack::LookAt(const Vector3D& eye, const Vector3D& center, Vector3D up)
{
    Top().LookAt(eye, center, up);
}

void OpenGLMatrixStack::LookAt(const GPSLocation& eye, const GPSLocation& center, Vector3D up)
{
    Top().LookAt(eye, center, up);
}

void OpenGLMatrixStack::SetPerspective(double fovy, double aspect, double zNear, double zFar)
{
    const auto projection = glm::perspectiveRH_NO(glm::radians(fovy), aspect, zNear, zFar);
    Top() = toSdk(toGlm(Top()) * projection);
}

void OpenGLMatrixStack::SetOrthographic(double zLeft, double zRight, double zTop, double zBottom, double zNear, double zFar)
{
    Top().SetOrthographic(zLeft, zRight, zTop, zBottom, zNear, zFar);
}

void OpenGLMatrixStack::ApplyShadowModelMatrix(const GPSLocation& loc, float heightAbovePlane, const Vector4D& lightDir, const QuarternionD& qPlane)
{
    Top().ApplyShadowModelMatrix(loc, heightAbovePlane, lightDir, qPlane);
}

void OpenGLMatrixStack::LoadIdentity()
{
    Top().LoadIdentity();
}

void OpenGLMatrixStack::PreScale(float x, float y, float z)
{
    if (_Type == View)
        Top().PreScale(1.0f / x, 1.0f / y, 1.0f / z);
    else
        Top().PreScale(x, y, z);
}

void OpenGLMatrixStack::Scale(float x, float y, float z)
{
    if (_Type == View)
        Top().Scale(1.0f / x, 1.0f / y, 1.0f / z);
    else
        Top().Scale(x, y, z);
}

void OpenGLMatrixStack::Translate(float x, float y, float z)
{
    if (_Type == View)
        Top().Translate(-x, -y, -z);
    else
        Top().Translate(x, y, z);
}

void OpenGLMatrixStack::Rotate(float x, float y, float z)
{
    if (_Type == View)
        Top().RotateView(x, y, z);
    else
        Top().RotateModel(x, y, z);
}

void OpenGLMatrixStack::TranslateLocation(const GPSLocation& loc)
{
    if (_Type == View)
        Top().ApplyViewMatrix(loc);
    else
        Top().ApplyModelMatrix(loc);
}

OpenGLPipeline::OpenGLPipeline() :
    _p(OpenGLMatrixStack::Projection),
    _m(OpenGLMatrixStack::Model),
    _v(OpenGLMatrixStack::View)
{
    _Frustum.push(Frustum());
    _zoom.LoadIdentity();
}

void OpenGLPipeline::applyScreenProjection(OpenGLPipeline& p, int x, int y, int cx, int cy)
{
    p.GetProjection().LoadIdentity();
    p.GetProjection().SetOrthographic(x, x+cx, y+cy, y , -1, 1);
    p.GetModel().LoadIdentity();
    p.GetView().LoadIdentity();
}

OpenGLPipeline& OpenGLPipeline::Get(unsigned int camID)
{
    static std::map<unsigned int, OpenGLPipeline> cameras;
    static int lastcamID = -1;
    static OpenGLPipeline* lastPipeline = 0;

    if (lastcamID != camID)
    {
        lastcamID = camID;
        OpenGLPipeline& pipeline = cameras[camID];
        pipeline._camID = camID;
        lastPipeline = &pipeline;
    }

    return *lastPipeline;
}

void OpenGLPipeline::Push()
{
    _m.Push();
    _v.Push();
    _Frustum.push(Frustum());
}


void OpenGLPipeline::ApplyMaterialToShader(QOpenGLShaderProgram& progID, Vector4F ambient,Vector4F diffuse,Vector4F specualar,float shininess)
{
    progID.setUniformValue("material.ambient", ambient.x, ambient.y, ambient.z, ambient.w);
    progID.setUniformValue("material.diffuse", diffuse.x, diffuse.y, diffuse.z, diffuse.w);
    progID.setUniformValue("material.specular", specualar.x, specualar.y, specualar.z, specualar.w);
    progID.setUniformValue("material.shininess", shininess);
}

void OpenGLPipeline::ApplyLightToShader(QOpenGLShaderProgram &progID, Vector4F ambient, Vector4F diffuse, Vector4F specualar, float shininess)
{
    progID.setUniformValue("light0.ambient", ambient.x, ambient.y, ambient.z, ambient.w);
    progID.setUniformValue("light0.diffuse", diffuse.x, diffuse.y, diffuse.z, diffuse.w);
    progID.setUniformValue("light0.specular", specualar.x, specualar.y, specualar.z, specualar.w);
    progID.setUniformValue("light0.shininess", shininess);
}

int OpenGLPipeline::GetVertexAttribId(QOpenGLShaderProgram &progID)
{
    return (int)progID.attributeLocation("vertexIn");
}

int OpenGLPipeline::GetColorAttribId(QOpenGLShaderProgram &progID)
{
    return (int)progID.attributeLocation("colorIn");
}

int OpenGLPipeline::GetNormalAttribId(QOpenGLShaderProgram &progID)
{
    return (int)progID.attributeLocation("normalIn");
}

int OpenGLPipeline::GetTextureAttribId(QOpenGLShaderProgram &progID)
{
    return (int)progID.attributeLocation("textureIn");
}

void OpenGLPipeline::bindMatrices(QOpenGLShaderProgram& progID )
{
    Matrix4x4D MV = GetModelView();
    Matrix4x4D MVP = toSdk(toGlm(GetProjection().Top()) * toGlm(MV));

    Frustum& frustum = const_cast<Frustum&>(_Frustum.top());

    for (int i = Frustum::Left; i < Frustum::Frustrum_Plane_Count; ++i)
        MVP.ExtractPlane(frustum, i);

    // Qt accepts the SDK row-major values and stores them column-major for upload.
    progID.setUniformValue("modelViewMatrix", QMatrix4x4(MV.toFloat().ptr()));
    progID.setUniformValue("projectionMatrix", QMatrix4x4(GetProjection().Top().toFloat().ptr()));
    progID.setUniformValue("modelViewProjectionMatrix", QMatrix4x4(MVP.toFloat().ptr()));
    progID.setUniformValue("normalMatrix", QMatrix3x3(GetNormal().ptr()));
}

void OpenGLPipeline::ApplyLightBPMV(QOpenGLShaderProgram& progID)
{
    char buf[64];
    sprintf(buf, "lightModelViewProjectionMatrix%d", _camID);
    progID.setUniformValue(buf, QMatrix4x4(GetBMVP().toFloat().ptr()));
}

#ifdef WIN32
void OpenGLPipeline::bindLegacyMatrices()
{
    Matrix4x4D MV = GetModelView();
    Matrix4x4D MVP = toSdk(toGlm(GetProjection().Top()) * toGlm(MV));

    Frustum& frustum = const_cast<Frustum&>(_Frustum.top());

    for (int i = Frustum::Left; i < Frustum::Frustrum_Plane_Count; ++i)
        MVP.ExtractPlane(frustum, i);

    glMatrixMode(GL_PROJECTION);
    glLoadMatrixd(GetProjection().Top().Transpose().ptr());
    glMatrixMode(GL_MODELVIEW);
    glLoadMatrixd(MV.Transpose().ptr());
}
#endif

void OpenGLPipeline::Pop()
{
    _Frustum.pop();
    _m.Pop();
    _v.Pop();
}

void OpenGLPipeline::setLocation(GPSLocation loc)
{
    _location = loc;
}

void OpenGLPipeline::setViewZoom(float zoom)
{
    _zoom.m33 = 1.0f / zoom;
    GetView().Scale(1.0f, 1.0f, zoom);
}

const Frustum& OpenGLPipeline::GetFrustum() const
{
    return _Frustum.top();
}

OpenGLMatrixStack& OpenGLPipeline::GetProjection()
{
    return _p;
}

OpenGLMatrixStack& OpenGLPipeline::GetModel()
{
    return _m;
}

OpenGLMatrixStack& OpenGLPipeline::GetView()
{
    return _v;
}

Matrix4x4D OpenGLPipeline::GetModelView()
{
    return toSdk(toGlm(_v.Top()) * toGlm(_m.Top()));
}

Matrix4x4D OpenGLPipeline::GetMVP()
{
    return toSdk(toGlm(_p.Top()) * toGlm(GetModelView()));
}

Matrix4x4D OpenGLPipeline::GetBMVP()
{
    return toSdk(toGlm(BiasMatrix4x4D::get()) * toGlm(_p.Top()) * toGlm(GetModelView()));

}

Matrix3x3F OpenGLPipeline::GetNormal()
{
    return _zoom * GetModelView().Inverse().Transpose().toFloat();
}

