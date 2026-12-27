#include "stdafx.h"
#include "ObjMeshRigidBody.h"
#include "OpenGLRenderer.h"
#include <QOpenGLShaderProgram>

#include <QDir>
#include <QFileInfo>
#include <QtLogging>
#include <utility>

ObjMeshRigidBody::ObjMeshRigidBody(std::string name, QString objFile, LegacyGeometry geometry, Type type)
    : JSONRigidBody(std::move(name), type), _objFile(std::move(objFile)), _geometry(std::move(geometry))
{
}

void ObjMeshRigidBody::initialiseGeometry()
{
    // The original mass properties apply independently of the visual asset.
    setCG(_geometry.centreOfGravity.toDouble());
    setInertiaMatrix(physicalInertia().toDouble());
    loadVisualMesh();
}

void ObjMeshRigidBody::loadVisualMesh()
{
    const QDir root(QString::fromStdString(getPath()));
    const auto resolveTexture = [&root](const QString& name) {
        const QString path = root.absoluteFilePath(name);
        return QFileInfo(path).isFile() ? path : QString();
    };
    const auto geometry = AircraftObj::import(root.filePath(_objFile), {}, resolveTexture);
    if (!geometry)
        return;

    auto model = std::make_unique<AircraftObj::Model>();
    if (!model->upload(*geometry, _textures))
    {
        qWarning("Could not upload OBJ mesh %s", qPrintable(_objFile));
        return;
    }

    _partPivots.clear();
    for (const auto& part : model->parts)
        _partPivots.push_back(pivots()[part.name]);
    _model = std::move(model);
}

void ObjMeshRigidBody::releaseGraphics()
{
    _model.reset();
    _textures.clear();
    _partPivots.clear();
}

Matrix3x3F ObjMeshRigidBody::physicalInertia() const
{
    return _geometry.inertia;
}

std::optional<BoundingBox> ObjMeshRigidBody::renderBounds() const
{
    return _geometry.bounds;
}

void ObjMeshRigidBody::renderMesh(Renderer* renderer, unsigned int shadowMaps)
{
    if (!_model)
        return;

    _model->bind(*renderer);
    for (std::size_t first = 0; first < _model->parts.size();)
    {
        auto* pivot = _partPivots[first];
        std::size_t end = first + 1;
        while (end < _model->parts.size() && _partPivots[end] == pivot)
            ++end;
        if (pivot)
            _model->draw(*renderer, first, end, shadowMaps, [pivot](unsigned int cam) { pivot->applyTransform(cam); });
        else
            _model->draw(*renderer, first, end, shadowMaps);
        first = end;
    }
    renderer->progId().setUniformValue("useTex", 0);
    renderer->progId().setUniformValue("useTexID", 0);
    _model->release(*renderer);
}
